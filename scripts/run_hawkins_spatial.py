#!/usr/bin/python3
"""Replay RC2 without reading reference positions. Use tests/run_ros_test.py
for an isolated master. The optional paced replay checks the actual ROS poses.
"""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import numpy as np
import yaml

from hawkins_recovery import DATA, ODOM, PKG, TOPICS, cloud_end, dump, log_guard, require


def stream(proc, out, session, bag_path):
    import rosbag
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, Imu, PointCloud2

    rospy.init_node('rc2_spatial_check', disable_signals=True)
    received = {'raw': [], 'corridor': []}

    def record(m, which):
        arrival = time.monotonic_ns()
        pose = m.pose.pose if which == 'raw' else m.pose
        p, q = pose.position, pose.orientation
        received[which].append((m.header.stamp.to_nsec(), arrival, m.header.frame_id,
                                [p.x, p.y, p.z, q.x, q.y, q.z, q.w]))

    subs = [rospy.Subscriber(ODOM, Odometry, record, 'raw', queue_size=512),
            rospy.Subscriber('/corridor/pose', PoseStamped, record, 'corridor', queue_size=512)]
    pubs = {key: rospy.Publisher(key, kind, queue_size=512)
            for key, kind in zip(TOPICS, (Image, Imu, PointCloud2))}
    deadline = time.monotonic()+12.
    while not all(x.get_num_connections() for x in subs+list(pubs.values())):
        require(proc.poll() is None and time.monotonic() < deadline, 'ROS connection timeout')
        time.sleep(.02)
    prefix = '/laserMapping/evaluation/pose_validity_observer_'
    rospy.set_param(prefix+'ready', session)
    offset, last_ns = None, -1
    with rosbag.Bag(str(bag_path)) as bag, (out/'delivery.csv').open('x') as delivery:
        print('topic,header_ns,coverage_ns,plan_ns,sent_ns', file=delivery)
        for topic, m, stamp in bag.read_messages():
            ns = m.header.stamp.to_nsec()
            require(topic in pubs and ns == stamp.to_nsec() and ns >= last_ns, 'Invalid RC2 input')
            last_ns = ns
            end = cloud_end(m) if topic == TOPICS[2] else ns
            if offset is None:
                offset = time.monotonic_ns() + 200_000_000 - ns
            plan = ns + offset
            time.sleep(max(0., (plan-time.monotonic_ns())*1e-9))
            require(proc.poll() is None, 'Mapper stopped early')
            sent = time.monotonic_ns()
            pubs[topic].publish(m)
            print(topic, ns, end, plan, sent, sep=',', file=delivery)
    time.sleep(2.)
    rospy.set_param(prefix+'drained', session)
    for sub in subs:
        sub.unregister()
    for name, rows in received.items():
        with (out/(name+'_received.tum')).open('x') as f, (out/(name+'_arrivals.csv')).open('x') as a:
            print('stamp_ns,arrival_ns,frame', file=a)
            for stamp, arrival, frame, values in rows:
                print(f'{stamp//10**9}.{stamp%10**9:09d}', *values, file=f)
                print(stamp, arrival, frame, sep=',', file=a)


def check(out, paced):
    clock = None
    for name in ('raw', 'gyro', 'inertial', 'corridor'):
        pose = np.loadtxt(out/(name+'_trajectory.tum'))
        require(pose.shape == (2756, 8) and np.isfinite(pose).all(), 'Incomplete '+name)
        if clock is None:
            clock = pose[:, 0]
        require(np.array_equal(clock, pose[:, 0]) and (np.diff(clock)>0).all() and
                np.max(np.diff(clock)) <= .200001, 'Wrong clock '+name)
        if paced and name in ('raw', 'corridor'):
            rx = np.loadtxt(out/(name+'_received.tum'))
            require(rx.shape == pose.shape and np.max(abs(rx[:, 0]-clock)) < 1e-6 and
                    np.max(abs(rx[:, 1:4]-pose[:, 1:4])) < 1e-7 and
                    np.allclose(abs((rx[:, 4:]*pose[:, 4:]).sum(1)), 1., atol=1e-7, rtol=0.),
                    'Received trajectory mismatch '+name)
    if paced:
        raw, corrected = [np.loadtxt(out/(name+'_arrivals.csv'), dtype=str, delimiter=',', skiprows=1)
                          for name in ('raw', 'corridor')]
        require(np.array_equal(raw[:, 0], corrected[:, 0]) and
                np.all(corrected[:, 2] == np.char.add(raw[:, 2], '_corridor')),
                'Inconsistent stamps or frame IDs')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--input', type=Path, default=DATA, help='Directory with livo.bag and valid_mask.png')
    parser.add_argument('--paced', action='store_true', help='1x ROS playback with external observation')
    parser.add_argument('--tau', type=float, default=10.)
    parser.add_argument('--grazing-noise', type=float, default=.015)
    args = parser.parse_args()
    out = args.output.resolve()
    inp = args.input.resolve()
    bag = inp/'livo.bag'
    mask = inp/'valid_mask.png'
    require(bag.is_file() and mask.is_file(), 'Missing rectified RC2 bag or mask')
    require(np.isfinite(args.tau) and args.tau>0. and np.isfinite(args.grazing_noise)
            and args.grazing_noise>=0., 'Invalid time constant or noise')
    out.mkdir(parents=True)
    session = 'rc2_spatial_'+uuid.uuid4().hex
    config = yaml.safe_load((PKG/'config/long_corridor.yaml').read_text())
    if args.paced:
        config['evaluation'].update(pose_validity_session=session, pose_validity_wait_for_observer=True)
    cfg = out/'config.yaml'
    cfg.write_text(yaml.safe_dump(config))
    cmd = ['roslaunch', '--skip-log-check', 'yh_livo', 'mapping_long_corridor.launch',
           'params_file:='+str(cfg), 'seq_name:='+session, 'save_pcd:=false', 'record_observations:=true',
           'image_valid_mask:='+str(mask), 'output_dir:='+str(out), f'corridor_tau_s:={args.tau}',
           f'grazing_noise_m:={args.grazing_noise}']
    if not args.paced:
        cmd.append('direct_bag_path:='+str(bag))
    dump(out/'session.json', dict(cmd=cmd, input=str(bag), paced=args.paced))
    env = dict(os.environ, OMP_NUM_THREADS='4', OPENBLAS_NUM_THREADS='1')
    (DATA.parent/'backups').mkdir(parents=True, exist_ok=True)
    with log_guard(out, session), (out/'launch.log').open('x') as log:
        proc = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            if args.paced:
                stream(proc, out, session, bag)
            else:
                require(proc.wait(timeout=600)==0, 'Mapping failed')
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=30)
    check(out, args.paced)
    print('Verified 2756 poses per stream in', out)
    # The offline result uses future visits and has no ROS publication.
    subprocess.run([sys.executable, '-B', str(PKG/'tools/offline/refine_corridor.py'), str(out)],
                   env=env, check=True)


if __name__ == '__main__':
    main()
