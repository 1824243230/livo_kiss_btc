#!/usr/bin/python3
"""Hawkins 1x external mapping timing. Run under an isolated run_ros_test.py master."""
import argparse
from bisect import bisect_left
from contextlib import contextmanager
from decimal import Decimal
import json
import os
from pathlib import Path
import platform
import re
import signal
import struct
import subprocess
import threading
import time

import numpy as np
import yaml

from run_comparison import HERE, ROOT, NS, RIG, digest, freeze, new_run, read, require, save

CAMERA, IMU, LIDAR = '/camera_1/image_rect', '/imu/data', '/velodyne_points'
ODOM = '/aft_mapped_to_init'
INPUTS = (CAMERA, IMU, LIDAR)
# Double conversion in measurementStamp() and six fractional digits in the init log.
STAMP_TOLERANCE_NS = 1000


def validate_sensor(sensor):
    base = yaml.safe_load((HERE/'sensor.yaml').read_text())
    for group, flag in [('saif', 'observability_en'), ('sa_vio', 'local_quality_en'),
                        ('evaluation', 'record_observations')]:
        if flag in sensor.get(group, {}):
            value = sensor[group][flag]
            require(type(value) is bool, 'invalid switch '+flag)
            base.setdefault(group, {})[flag] = value
    require(sensor == base, 'sensor differs from frozen inputs outside experimental switches')


def summarize(events, audit, init_ns):
    """Events are (topic, header_ns, monotonic_ns) tuples collected by one observer."""
    streams = {topic: [] for topic in (*INPUTS, ODOM)}
    for topic, stamp, wall in sorted(events, key=lambda e: e[2]):
        stream = streams[topic]
        require(not stream or stream[-1][0] < stamp, 'duplicate or reversed header '+topic)
        stream.append((stamp, wall))
    for topic in INPUTS:
        require(len(streams[topic]) == audit['counts'][topic], 'incomplete observation '+topic)
    imu = streams[IMU]
    rate = (imu[-1][0]-imu[0][0]) / (imu[-1][1]-imu[0][1])
    require(.99 < rate < 1.01, 'not an external 1x replay')
    # In LIVO the image stamp defines the joint LiDAR/IMU/visual update.
    end = min(audit['latest_imu_ns'], audit['latest_point_ns'])
    frames = [(s, t) for s, t in streams[CAMERA] if init_ns+STAMP_TOLERANCE_NS < s <= end]
    require(frames and streams[ODOM], 'no steady-state frames')
    stamps, arrivals = zip(*frames)
    delays, indices, publications = [], [], []
    for stamp, wall in streams[ODOM]:
        idx = bisect_left(stamps, stamp-STAMP_TOLERANCE_NS)
        require(idx < len(stamps) and abs(stamps[idx]-stamp) <= STAMP_TOLERANCE_NS,
                'unmatched odometry '+str(stamp))
        require(not indices or idx > indices[-1], 'duplicate odometry for camera frame')
        require(wall >= arrivals[idx], 'odometry precedes input at observer')
        indices.append(idx)
        publications.append(wall)
        delays.append((wall-arrivals[idx])/1e6)

    # A later output retires all earlier skipped frames. They still count as drops.
    queue = []
    for i, wall in enumerate(arrivals):
        count = bisect_left(publications, wall)
        queue.append(i+1 - (indices[count-1]+1 if count else 0))
    deciles = [float(np.median(x)) for x in np.array_split(queue, min(10, len(queue)))]
    steps = np.diff(deciles)
    growing = deciles[-1] > deciles[0] and np.count_nonzero(steps > 0) >= 2
    p50, p95, p99 = np.percentile(delays, (50, 95, 99))
    published = set(indices)
    return dict(
        method='External observer, camera receipt to odometry receipt, monotonic_ns',
        queue_method='Outstanding image updates at each arrival through most recent odometry',
        trend_method='Median backlog rises in at least two decile transitions and ends higher',
        rate=rate, initial_wait_s=(publications[0]-min(streams[t][0][1] for t in INPUTS))/NS,
        initialization_stamp_ns=init_ns, coverage_end_ns=end,
        expected_frames=len(frames), published_frames=len(indices),
        dropped_frames=len(frames)-len(indices),
        dropped_image_ns=[s for i, s in enumerate(stamps) if i not in published],
        p50_ms=float(p50), p95_ms=float(p95), p99_ms=float(p99),
        peak_backlog_frames=max(queue), backlog_deciles=deciles, sustained_growth=bool(growing))


@contextmanager
def child(command, log):
    with log.open('x') as out:
        proc = subprocess.Popen(command, stdout=out, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise


def wait_until(check, process, label, seconds=25):
    deadline = time.monotonic()+seconds
    while not check():
        require(process.poll() is None, 'process exited waiting for '+label)
        require(time.monotonic() < deadline, 'timeout waiting for '+label)
        time.sleep(.05)


def capture(out, commands):
    import rosgraph
    import rospy
    from std_srvs.srv import SetBool

    rospy.init_node('online_probe', anonymous=True, disable_signals=True, disable_rostime=True)
    master = rosgraph.Master(rospy.get_name())
    lock = threading.Lock()
    last_message = [0]
    with (out/'events.jsonl').open('x', buffering=1) as log:
        def record(message, topic):
            wall = time.monotonic_ns()
            _, sec, nsec = struct.unpack_from('<III', message._buff)
            with lock:
                last_message[0] = max(last_message[0], wall)
                log.write(json.dumps([topic, sec*NS+nsec, wall])+'\n')

        handles = [rospy.Subscriber(topic, rospy.AnyMsg, record, callback_args=topic,
                                   queue_size=256, buff_size=2**24)
                   for topic in (*INPUTS, ODOM)]
        try:
            with child(commands['mapper'], out/'mapper.log') as mapper:
                def ready():
                    subs = dict(master.getSystemState()[1])
                    return all('/laserMapping' in subs.get(t, []) for t in INPUTS)
                wait_until(ready, mapper, 'mapper subscriptions')
                params = rospy.get_param('/laserMapping')
                save(out/'params.json', params)
                require(rospy.get_param('/use_sim_time') and not params['common']['direct_bag_path']
                        and params['evaluation']['output_dir'] == str(out/'mapping'),
                        'incorrect mapper mode or output path')
                with child(commands['player'], out/'player.log') as player:
                    service = '/online_player/pause_playback'
                    rospy.wait_for_service(service, timeout=20)
                    wait_until(lambda: all(h.get_num_connections() == 1 for h in handles),
                               player, 'observer subscriptions')
                    # The mapper subscribes separately from the timing observer.
                    # Master registration alone can precede the TCPROS handshake.
                    from xmlrpc.client import ServerProxy
                    with ServerProxy(master.lookupNode('/laserMapping')) as node:
                        def connected():
                            code, _, rows = node.getBusInfo(rospy.get_name())
                            topics = {r[4] for r in rows if len(r)>=6 and r[2]=='i' and r[5]}
                            return code == 1 and set(INPUTS) <= topics
                        wait_until(connected, mapper, 'mapper transports')
                    require(rospy.ServiceProxy(service, SetBool)(False).success, 'resume failed')
                    wait_until(lambda: player.poll() is not None, mapper, 'playback', 165)
                    require(player.returncode == 0, 'player exited '+str(player.returncode))
                    # Drain outstanding updates and retain a failed run if the mapper stalls.
                    wait_until(lambda: time.monotonic_ns()-last_message[0] >= 2*NS,
                               mapper, 'draining mapper', 30)
                    require(mapper.poll() is None, 'mapper stopped during playback')
        finally:
            for handle in handles:
                handle.unregister()
            rospy.signal_shutdown('end of measurement')


def recompute(out):
    audit = read(out/'mapping_inputs.json')['audit']
    anchors = re.findall(r'Stationary IMU initialization accepted at (\d+\.\d+)',
                         (out/'mapper.log').read_text(errors='replace'))
    require(len(anchors) == 1, 'missing or repeated IMU initialization')
    with (out/'events.jsonl').open() as raw:
        return summarize(map(json.loads, raw), audit, int(Decimal(anchors[0])*NS))


def run(sensor, out):
    manifest = freeze(out, mapping_only=True)
    config = yaml.safe_load(sensor.read_text())
    validate_sensor(config)
    (out/'sensor.yaml').write_text(yaml.safe_dump(config))
    commands = dict(
        mapper=['roslaunch', 'sa_livo', 'mapping_livo_loop.launch',
                'params_file:='+str(out/'sensor.yaml'), 'camera_params_file:='+str(HERE/'camera.yaml'),
                'output_dir:='+str(out/'mapping'), 'calibration_id:='+RIG,
                'loop_enabled:=true', 'use_sim_time:=true'],
        player=['/opt/ros/noetic/lib/rosbag/play', '--clock', '--pause', '--rate', '1',
                '--bags', manifest['input']['input/outbound.bag']['path'], '__name:=online_player'])
    lib = ROOT/'devel/lib'
    binaries = [lib/'sa_livo/fastlivo_mapping', *sorted(lib.glob('lib*.so'))]
    threads = dict(OMP_NUM_THREADS='4', OPENBLAS_NUM_THREADS='1')
    os.environ.update(threads)
    save(out/'request.json', dict(commands=commands, host=platform.node(), threads=threads,
                                  sensor_sha256=digest(sensor), probe_sha256=digest(__file__),
                                  binaries={p.name:digest(p) for p in binaries}))
    capture(out, commands)
    result = recompute(out)
    result['sha256'] = {name:digest(out/name) for name in
                        ('sensor.yaml', 'request.json', 'params.json', 'mapping_inputs.json',
                         'mapper.log', 'player.log', 'events.jsonl')}
    save(out/'metrics.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensor', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    out = new_run(args.out)
    try:
        print(json.dumps(run(args.sensor, out), indent=2))
    except Exception as exc:
        save(out/'failure.json', dict(error=repr(exc), sensor=str(args.sensor)))
        raise


if __name__ == '__main__':
    main()
