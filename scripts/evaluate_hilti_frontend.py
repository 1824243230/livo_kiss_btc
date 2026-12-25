#!/usr/bin/python3
"""Compare complete Hilti exp18 frontends on the same 766 measured IMU poses.

Pass one directory per direct bag replay, with record_observations enabled
and the roslaunch parameter dump and console log as params.yaml and launch.log.
"""
import argparse
import csv
import hashlib
import math
from itertools import zip_longest
from pathlib import Path

import numpy as np
import yaml

import ncd_common as c


DATA = Path(__file__).resolve().parents[1] / 'data' / 'Hilti-2021_exp18_corridor_lower_gallery_2'
TRUTH = DATA / 'exp18_corridor_lower_gallery_2_imu.txt'
# First and last measured GT timestamps covered by the complete 900-sample LIO baseline.
WINDOW_NS = (1649856230023408000, 1649856314319139000)
# SHA256 of the original cam0 header timestamps, one decimal nanosecond value per line.
CAMERA_SHA = 'd13572ac19ae983a60cd32e8cd171d14f866e7b5debaeb44cd1e3901bb884675'
INPUT_FIELDS = ('stamp_ns', 'header_ns', 'point_count', 'point_hash', 'imu_count', 'imu_hash')
# The IMU initialization duration changes which input slices reach the frontend.
INPUT_SHA = {
    30: '204d63724fcbe78e61fa4b081904f82d1ba531a8ad17faa66dc046379f39ec07',
    900: '0ca3ed4949c6a365f7bffb473751c7448067813f1a7e584f5be3ada5b25c4bdc',
}


def anchors(truth, reference):
    first, last = WINDOW_NS
    if reference:
        tracks = [c.read_tum(d / 'raw_trajectory.tum') for d in reference]
        first = max(t.times[0] for t in tracks)
        last = min(t.times[-1] for t in tracks)
    # Never interpolate truth through outages, or shrink the window to fit a candidate.
    mask = (truth.times >= first) & (truth.times <= last)
    times = truth.times[mask]
    if len(times) != 766 or (times[0], times[-1]) != WINDOW_NS:
        raise ValueError('expected the 766 exp18 anchors, include a complete 900-sample LIO reference')
    return c.Trajectory(times, truth.poses[mask])


def audit(directory, track, *, on_observation=None):
    """Check a full run, optionally collecting diagnostics from the same rows."""
    params = yaml.safe_load((directory / 'params.yaml').read_text())
    log = (directory / 'launch.log').read_text(errors='replace')
    if (params['/laserMapping/common/img_rate_hz'] != 0 or not params['/laserMapping/common/img_en']
            or params['/laserMapping/loop_closure/enabled']
            or 'finished: imu=43656 lidar=1094 img=4376' not in log
            or 'queued=4376 rate_filtered=0 queue_evictions=0' not in log
            or 'process has finished cleanly' not in log):
        raise ValueError('expected a complete native-rate exp18 replay with loop closure disabled')

    init = params['/laserMapping/imu/imu_int_frame']
    directional = params['/laserMapping/saif/observability_en']
    headers, latency = [], []
    admitted, peak_speed = 0, 0.
    last_insert, longest_pause = track.times[0], 0
    digest = hashlib.sha256()
    with (directory / 'observations.csv').open() as obs, (directory / 'livo_quality.csv').open() as quality:
        for stamp, row, q in zip_longest(track.times, csv.DictReader(obs), csv.DictReader(quality)):
            if stamp is None or not row or not q or abs(int(row['stamp_ns']) - stamp) > 1000:
                raise ValueError('trajectory and observation logs disagree')
            if q['finite'] != '1' or (row['admitted'], q['map_blocked']) not in (('0', '1'), ('1', '0')):
                raise ValueError(f'invalid state or inconsistent admission at {stamp}')
            speed = math.hypot(float(row['vx']), float(row['vy']), float(row['vz']))
            if not math.isfinite(speed):
                raise ValueError(f'invalid velocity at {stamp}')
            peak_speed = max(peak_speed, speed)
            if row['admitted'] == '1':
                if directional and (row['solved'] != '1' or int(row['plane_supports']) < 6
                                    or int(row['rank']) < 3 or int(row['observable_rank']) != 6):
                    raise ValueError(f'insufficient directional support for map insertion at {stamp}')
                admitted += 1
                last_insert = stamp
            else:
                longest_pause = max(longest_pause, stamp - last_insert)
            latency.append(float(q['frontend_ms']))
            headers.append(int(row['header_ns']))
            digest.update((','.join(row[k] for k in INPUT_FIELDS) + '\n').encode())
            if on_observation is not None:
                on_observation(row)
    last_observed = headers[-1]
    with (directory / 'rejected_observations.csv').open() as rejected:
        headers.extend(int(r['header_ns']) for r in csv.DictReader(rejected))
    cam = ''.join(f'{ns}\n' for ns in sorted(headers))
    if hashlib.sha256(cam.encode()).hexdigest() != CAMERA_SHA:
        raise ValueError('camera headers differ from the original 4376 messages')
    if last_observed != max(headers):
        raise ValueError('trajectory ended before the final exp18 image')
    if not np.isfinite(latency).all() or min(latency) < 0:
        raise ValueError('invalid frontend timing')
    if digest.hexdigest() != INPUT_SHA.get(init):
        raise ValueError(f'no matching native LiDAR/IMU input digest for {init} initialization samples')
    return (init, admitted, np.percentile(latency, [95, 99]), peak_speed,
            longest_pause / c.NS, (track.times[-1] - last_insert) / c.NS)


def aligned_errors(track, gt):
    """Return per-anchor position (m) and angle (deg) errors after one global fit."""
    if (track.times[0] > gt.times[0] or track.times[-1] < gt.times[-1]
            or np.any(np.diff(track.times) > c.MAX_GAP)):
        raise ValueError('incomplete trajectory or pose gap above 200 ms')
    poses = np.array([track.at(t) for t in gt.times])
    alignment = c.fit_rigid(poses[:, :3, 3], gt.poses[:, :3, 3])
    return np.array([c.errors(ref, alignment @ pose) for ref, pose in zip(gt.poses, poses)])


def rmse(errors):
    return np.sqrt(np.mean(errors ** 2, axis=0))


def score(track, gt):
    return rmse(aligned_errors(track, gt))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    parser.add_argument('--truth', type=Path, default=TRUTH)
    parser.add_argument('--anchor', type=Path, action='append',
                        help='derive the fixed window from reference run(s), including a 900-sample LIO run')
    args = parser.parse_args()
    results = []
    current = args.truth
    try:
        truth = c.read_tum(args.truth)
        gt = anchors(truth, args.anchor)
        for current in args.runs:
            track = c.read_tum(current / 'raw_trajectory.tum')
            init, admitted, (p95, p99), peak, pause, end_pause = audit(current, track)
            position, angle = score(track, gt)
            tail = (track.times[-1] - gt.times[-1]) / c.NS
            flag = 'REVIEW' if peak > 10 or pause > 5 else '-'
            results.append(f'{current.name:<22} {100*position:9.4f} {angle:10.4f} {p95:8.3f} {p99:8.3f} '
                           f'{admitted:5}/{len(track.times):<5} {tail:8.3f} {init:5} {INPUT_SHA[init][:12]} '
                           f'{peak:8.3f} {pause:10.3f} {end_pause:10.3f} {flag}')
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        parser.error(f'{current} - {exc}')

    print(f'SE(3) alignment on {len(gt.times)}/{len(truth.times)} IMU GT samples [{gt.times[0]}, {gt.times[-1]}] ns')
    print('Native input counts (IMU/LiDAR/cam0) 43656/1094/4376, cam0 headers verified, zero filtered/evicted')
    print('REVIEW flags possible tracking loss on this walk only (peak >10 m/s or map updates paused >5 s).')
    print('run                      RMSE_cm   RMSE_deg   P95_ms   P99_ms  admitted   no_GT_s  init input_sha256 '
          'peak_m/s max_stop_s end_stop_s flag')
    print(*results, sep='\n')


if __name__ == '__main__':
    main()
