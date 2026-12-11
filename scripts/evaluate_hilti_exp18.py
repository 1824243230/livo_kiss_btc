#!/usr/bin/python3
"""Prepare independent Hilti exp18 segments and capture a native SA-LIVO cold start."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct

import ncd_common as c
import numpy as np

PROFILE = dict(image='/alphasense/cam0/image_raw', imu='/alphasense/imu', lidar='/hesai/pandar')


def verify_inputs(source, segments_path, output):
    """Check native header cadence and bind each cropped stream to the original messages."""
    import rosbag
    segments = c.read_json(segments_path)
    origin_ns = c.ns(segments['origin'])
    names = ('full', 'prior', 'query')
    timestamps = {topic: [] for topic in PROFILE.values()}
    def digests():
        return {topic: hashlib.sha256() for topic in PROFILE.values()}
    expected = {name: digests() for name in names}
    def add_hash(digest, stamp, message_digest):
        digest.update(struct.pack('<Q', stamp))
        digest.update(message_digest)
    with rosbag.Bag(str(source)) as bag:
        for topic, raw, stamp in bag.read_messages(list(PROFILE.values()), raw=True):
            data = raw[1]
            _, sec, nsec = struct.unpack_from('<III', data)
            record = stamp.to_nsec()
            message_digest = hashlib.sha256(data).digest()
            timestamps[topic].append(sec * c.NS + nsec)
            add_hash(expected['full'][topic], record, message_digest)
            if record < origin_ns + 46 * c.NS:
                add_hash(expected['prior'][topic], record, message_digest)
            if record >= origin_ns + 62 * c.NS:
                add_hash(expected['query'][topic], record, message_digest)
    def frequency(stamps):
        dt = np.diff(stamps).astype(float) / c.NS
        if not len(dt) or np.any(dt <= 0):
            raise ValueError('empty stream or nonmonotonic input headers')
        return dict(count=len(stamps), first_header_ns=stamps[0], last_header_ns=stamps[-1],
                    mean_hz=float(1 / dt.mean()), median_interval_ms=float(np.median(dt) * 1000),
                    max_interval_ms=float(dt.max() * 1000))
    result = dict(original_bag=str(source), full={}, segments={})
    for topic, stamps in timestamps.items():
        result['full'][topic] = dict(**frequency(stamps), stream_sha256=expected['full'][topic].hexdigest())
    for name in ('prior', 'query'):
        target = segments['segments'][name]
        seen = {topic: [] for topic in PROFILE.values()}
        actual = digests()
        with rosbag.Bag(target['path']) as bag:
            for topic, raw, t in bag.read_messages(list(PROFILE.values()), raw=True):
                data = raw[1]
                _, sec, ns = struct.unpack_from('<III', data)
                seen[topic].append(sec * c.NS + ns)
                add_hash(actual[topic], t.to_nsec(), hashlib.sha256(data).digest())
        checked = {}
        for topic, stamps in seen.items():
            if actual[topic].digest() != expected[name][topic].digest() or len(stamps) != target['counts'][topic]:
                raise ValueError(f'{name} {topic} differs from original stream')
            checked[topic] = dict(**frequency(stamps), stream_sha256=actual[topic].hexdigest(),
                                  matches_original_record_times_and_serialized_messages=True)
        result['segments'][name] = checked
    c.write_json(output, result)


def split(source, dest):
    import rosbag
    import rospy
    dest.mkdir(parents=True, exist_ok=True)
    with rosbag.Bag(str(source)) as original:
        origin = original.get_start_time()
        spans = [('prior', None, origin + 46.), ('query', origin + 62., None)]
        result = dict(source=str(source), origin=origin, streams=PROFILE, segments={})
        for name, begin, end in spans:
            path = dest / (name + '.bag')
            if path.exists():
                raise FileExistsError(path)
            counts = dict.fromkeys(PROFILE.values(), 0)
            first, last = {}, {}
            with rosbag.Bag(str(path), 'w') as segment:
                for topic, message, stamp, header in original.read_messages(
                        list(PROFILE.values()), rospy.Time.from_sec(begin) if begin else None,
                        rospy.Time.from_sec(end) if end else None, raw=True, return_connection_header=True):
                    if end and stamp.to_sec() >= end:
                        continue
                    segment.write(topic, message, stamp, raw=True, connection_header=header)
                    counts[topic] += 1
                    first.setdefault(topic, stamp.to_nsec())
                    last[topic] = stamp.to_nsec()
            if not all(counts.values()):
                raise ValueError('missing input in ' + str(path))
            result['segments'][name] = dict(path=str(path), counts=counts, first_ns=first, last_ns=last)
        c.write_json(dest / 'segments.json', result)


def localize(bag, prior, out, stationary, record_load):
    import rosbag
    import subprocess
    import evaluate_ncd as cli
    import ncd_replay as replay
    out.mkdir(parents=True, exist_ok=False)
    trial = out / 'capture'
    trial.mkdir()
    with rosbag.Bag(str(bag)) as recording:
        sequence = dict(bag=str(bag), begin=recording.get_start_time(), end=recording.get_end_time())
    command = ['roslaunch', 'sa_livo', 'hilti_exp18.launch', 'use_sim_time:=true',
               'output_dir:=' + str(trial), 'map_path:=' + str(prior),
               'motion_query:=' + str(not stationary).lower()]
    c.write_json(out / 'manifest.json', dict(profile=PROFILE, sequences={'exp18': sequence},
                                          prior=str(prior), prior_sha256=c.sha(prior),
                                          thresholds={'clock_wait_s': 5}))
    c.write_json(trial / 'request.json', dict(offset=0., initial_pose=None))
    params = cli.effective(command)
    key = '/laserMapping/evaluation/save_relocalization_queries'
    subprocess.run(['rosparam', 'set', key, 'true'], check=True)
    params[key] = True
    c.write_json(trial / 'params.json', params)
    c.write_json(trial / 'launch_command.json', command)
    if not record_load:
        return replay.capture(out, trial, 'exp18', prior, launch_command=command)
    with (trial / 'host_vmstat.txt').open('w') as log:
        monitor = subprocess.Popen(['vmstat', '-w', '-t', '1'], stdout=log)
        try:
            return replay.capture(out, trial, 'exp18', prior, launch_command=command)
        finally:
            monitor.terminate()
            monitor.wait()


def duplicate_map(prior, output):
    """Create a spatially separated copy of every real map point for an ambiguity control."""
    import yaml
    points = c.read_cloud(prior)
    if np.ptp(points[:,0]) >= 350.:
        raise ValueError('prior is too wide for a disjoint 350 m copy')
    both = np.concatenate([points, points + np.array([350.,0.,0.])]).astype('<f4')
    meta = yaml.safe_load(Path(str(prior) + '.yaml').read_text())
    meta['version'] += '_duplicate_x350'
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('xb') as f:
        text = ('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                'WIDTH %d\nHEIGHT 1\nPOINTS %d\nDATA binary\n' % (len(both),len(both)))
        f.write(text.encode())
        f.write(both.tobytes())
    Path(str(output)+'.yaml').write_text(yaml.safe_dump(meta))


def check_ambiguity(run):
    trial = run / 'capture'
    manifest = c.read_json(run/'manifest.json')
    capture = c.read_json(trial/'capture.json')
    searches, ambiguous = set(), set()
    poses = valid = 0
    last = None
    with (trial/'events.jsonl').open() as f:
        for line in f:
            row = json.loads(line)
            if row['kind'] == 'pose':
                poses += 1
            elif row['kind'] == 'progress':
                last = row['state']
                valid += int(row['valid'])
                if last == 'RELOCALIZING':
                    searches.add((row['epoch'], row['attempt']))
            elif row['kind'] == 'status' and row['reason'] == 'ambiguous global candidates':
                ambiguous.add(row['attempt'])
    bound = c.sha(manifest['prior']) == manifest['prior_sha256']
    passed = bool(bound and capture['complete'] and searches and ambiguous and not poses and not valid)
    result = dict(passed=passed, complete=capture['complete'], map_bound=bound, searches=len(searches),
                  explicit_ambiguity_events=len(ambiguous), poses=poses, valid_progress=valid, last_state=last)
    c.write_json(run/'negative_control.json', result)
    print(json.dumps(result))
    return 0 if passed else 1


def matched(track, truth):
    pairs = []
    for stamp, pose in zip(track.times, track.poses):
        ref = truth.at(stamp)
        if ref is not None:
            pairs.append((int(stamp), pose, ref))
    return pairs


def transform(pairs):
    return c.fit_rigid([p[:3, 3] for _, p, _ in pairs], [g[:3, 3] for _, _, g in pairs])


def errors(pairs, alignment):
    if not pairs:
        return dict(samples=0)
    values = np.array([c.errors(ref, alignment @ pose) for _, pose, ref in pairs])
    return dict(samples=len(values), first_ns=pairs[0][0], first_m_deg=values[0].tolist(),
                translation_rmse_m=float(np.sqrt(np.mean(values[:, 0] ** 2))),
                median_m_deg=np.median(values, axis=0).tolist(), p95_m_deg=np.percentile(values, 95, axis=0).tolist(),
                exceed_0_5m_or_5deg=int(np.count_nonzero((values[:, 0] > .5) | (values[:, 1] > 5.))))


def score(output, truth_path):
    truth = c.read_tum(truth_path)
    segments = c.read_json(output / 'segments.json')
    result = dict(gt_rows=len(truth.times), gt_first_ns=int(truth.times[0]), gt_last_ns=int(truth.times[-1]),
                  max_interpolation_gap_s=c.MAX_GAP / c.NS, mapping={}, cold_starts={})
    for name, filename in [('off', 'raw_trajectory.tum'), ('on', 'optimized_trajectory.tum'),
                           ('live', 'optimized_trajectory.tum')]:
        if name != 'off' and not (output / name / filename).exists():
            continue
        track = c.read_tum(output / name / filename)
        pairs = matched(track, truth)
        result['mapping'][name] = dict(total=len(track.times), **errors(pairs, transform(pairs)))
    if 'on' in result['mapping']:
        result['mapping']['same_frontend'] = c.sha(output/'off/raw_trajectory.tum') == c.sha(output/'on/raw_trajectory.tum')
        if 'live' in result['mapping']:
            result['mapping']['live_vs_direct_same_raw_trajectory'] = c.sha(output/'live/raw_trajectory.tum') == c.sha(output/'on/raw_trajectory.tum')
            result['mapping']['live_vs_direct_same_optimized_map'] = c.sha(output/'live/optimized_map.pcd') == c.sha(output/'on/optimized_map.pcd')
    if (output/'mapping-10hz/off/raw_trajectory.tum').exists():
        tracks = [c.read_tum(p/'off/raw_trajectory.tum') for p in (output, output/'mapping-10hz')]
        common = [[], []]
        for stamp, ref in zip(truth.times, truth.poses):
            estimated = [t.at(stamp) for t in tracks]
            if all(p is not None for p in estimated):
                for series, pose in zip(common, estimated):
                    series.append((int(stamp), pose, ref))
        result['common_gt_timestamps'] = {name:errors(series, transform(series))
                                          for name,series in zip(('40Hz','10Hz'), common)}
    prior_track = c.read_tum(output / 'prior/optimized_trajectory.tum')
    prior = matched(prior_track, truth)
    continuous = c.read_tum(output / 'off/raw_trajectory.tum')
    result['prior_vs_continuous'] = errors(matched(prior_track, continuous), np.eye(4))
    boundary = c.ns(segments['origin']) + 30 * c.NS
    fit = [p for p in prior if p[0] < boundary]
    holdout = [p for p in prior if p[0] >= boundary]
    alignment = transform(fit)
    all_prior = transform(prior)
    result['prior_alignment'] = dict(fit=errors(fit, alignment), holdout=errors(holdout, alignment),
                                     split_ns=boundary, transform=alignment.tolist())
    for path in sorted(output.glob('*/capture/capture.json')):
        folder = path.parent
        capture = c.read_json(path)
        states, fixes, searches, reasons = [], [], set(), []
        with (folder / 'events.jsonl').open() as stream:
            for line in stream:
                row = json.loads(line)
                if row['kind'] == 'progress':
                    states.append(row)
                    if row['state'] == 'RELOCALIZING':
                        searches.add((row['epoch'], row['attempt']))
                if row['kind'] == 'pose':
                    fixes.append(row)
                if row['kind'] == 'status' and (not reasons or row['reason'] != reasons[-1]):
                    reasons.append(row['reason'])
        pairs, odometry = [], []
        for fix in fixes:
            ref = truth.at(fix['ns'])
            pose = c.pose(fix['xyz'], fix['quat'])
            if ref is not None:
                pairs.append((fix['ns'], pose, ref))
            unbroken = continuous.at(fix['ns'])
            if unbroken is not None:
                odometry.append((fix['ns'], pose, unbroken))
        times = {v['ns'] for v in fixes}
        intervals = []
        first = previous = None
        for state in states:
            stamp = state['ns']
            valid = state['state'] == 'TRACKING' and state['valid'] and stamp in times
            if first is not None and (not valid or stamp-previous > c.NS//2):
                intervals.append((first, previous))
                first = None
            if valid and first is None:
                first = stamp
            previous = stamp
        if first is not None:
            intervals.append((first, previous))
        result['cold_starts'][folder.parent.name] = dict(
            complete=capture['complete'], capture_error=capture.get('error'), pose_count=len(fixes),
            unique_searches=len(searches), last_state=states[-1]['state'] if states else None,
            first_fix_s=(fixes[0]['ns']-states[0]['ns'])/c.NS if fixes and states else None,
            first_external_gt_s=(pairs[0][0]-states[0]['ns'])/c.NS if pairs and states else None,
            last_reason=reasons[-1] if reasons else None,
            longest_continuous_s=max(((p-f)/c.NS for f,p in intervals), default=0.),
            independently_scored=errors(pairs, alignment),
            all_prior_alignment_diagnostic=errors(pairs, all_prior),
            continuous_mapping_diagnostic=errors(odometry, np.eye(4)))
    c.write_json(output / 'hilti_score.json', result)
    print(json.dumps(result, indent=2))


def scan_coverage(bag, prior, full_track, evidence, output):
    """Measure actual scan overlap at the independent continuous front-end pose."""
    import rosbag
    from scipy.spatial import cKDTree
    params = c.read_json(evidence.parent / 'params.json')
    extr = np.eye(4)
    extr[:3, :3] = np.reshape(params['/laserMapping/extrin_calib/extrinsic_R'], (3, 3))
    extr[:3, 3] = params['/laserMapping/extrin_calib/extrinsic_T']
    prefix = '/laserMapping/localization/'
    radius, leaf, threshold = (params[prefix+k] for k in ('query_radius', 'fine_resolution', 'correspondence_distance'))
    trajectory = c.read_tum(full_track)
    target = c.read_cloud(prior)
    tree = cKDTree(target)
    def centroid(points):
        _, idx = np.unique(np.floor(points/leaf).astype(np.int32), axis=0, return_inverse=True)
        return np.column_stack([np.bincount(idx, weights=x) for x in points.T]) / np.bincount(idx)[:, None]
    with rosbag.Bag(str(evidence)) as recorded:
        quality = [msg for _, msg, _ in recorded.read_messages(['/localization/status'])
                   if msg.source_stamp.to_nsec() and msg.state_name in ('TRACKING','DEGRADED','LOST')]
    rows = []
    last = -1.
    with rosbag.Bag(str(bag)) as sensor:
        start = sensor.get_start_time()
        for _, msg, _ in sensor.read_messages([PROFILE['lidar']]):
            stamp = msg.header.stamp.to_sec()
            if last >= 0 and stamp-last < .95:
                continue
            last = stamp
            fields = {f.name:f.offset for f in msg.fields}
            keys = ['x', 'y', 'z', 'timestamp']
            dtype = np.dtype(dict(names=keys, formats=['<f4','<f4','<f4','<f8'],
                                  offsets=[fields[k] for k in keys], itemsize=msg.point_step))
            raw = np.frombuffer(msg.data, dtype=dtype)
            xyz = np.column_stack([raw[k] for k in keys[:3]])
            ranges = np.linalg.norm(xyz, axis=1)
            keep = (ranges > params['/laserMapping/preprocess/blind']) & (ranges <= radius)
            poses = []
            bins = np.floor((raw['timestamp']-stamp)/.01).astype(int)
            for index in np.unique(bins[keep]):
                pose = trajectory.at(c.ns(stamp + .01*(index+.5)))
                if pose is not None:
                    mat = pose @ extr
                    poses.append(xyz[(bins==index)&keep] @ mat[:3,:3].T + mat[:3,3])
            ref = trajectory.at(c.ns(stamp+.05))
            if not poses or ref is None:
                continue
            source = centroid(np.concatenate(poses))
            center = (ref@extr)[:3,3]
            near = target[tree.query_ball_point(center, radius)]
            distance, ids = tree.query(source, k=12)
            inliers = distance[:,0] <= threshold
            neighbours = target[ids[inliers]]
            centered = neighbours-neighbours.mean(axis=1,keepdims=True)
            cov = np.swapaxes(centered,1,2)@centered
            eig, vec = np.linalg.eigh(cov)
            planar = (eig.sum(axis=1)>1e-9) & (eig[:,0]<=.1*eig.sum(axis=1))
            normal = vec[planar,:,0]
            arms = source[inliers]-center
            scale = max(1.,float(np.sqrt(np.mean(np.sum(arms**2,axis=1))))) if len(arms) else 1.
            J = np.column_stack([np.cross(arms[planar],normal)/scale,normal])
            H = np.linalg.eigvalsh(J.T@J)
            real = [m for m in quality if abs(m.source_stamp.to_sec()-(stamp+.05))<.12]
            rows.append(dict(t_s=stamp+.05-start, query_points=len(source), map_points_in_radius=len(near),
                query_to_map=float(np.mean(inliers)),map_to_query=float(np.mean(cKDTree(source).query(near)[0]<=threshold)) if len(near) else 0.,
                geometric_inliers=int(inliers.sum()),planar_inliers=int(planar.sum()),
                plane_eigen_ratio=max(0., float(H[0]/H[-1])) if H[-1]>0 else 0.,
                live_min_matches=min((m.matches for m in real),default=''),
                live_max_matches=max((m.matches for m in real),default='')))
    if not rows:
        raise ValueError('no scorable scans')
    with output.open('w') as f:
        w=csv.DictWriter(f, fieldnames=rows[0]);w.writeheader();w.writerows(rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest='action', required=True)
    s = subs.add_parser('split')
    s.add_argument('bag', type=Path)
    s.add_argument('output', type=Path)
    s = subs.add_parser('verify-inputs')
    s.add_argument('bag', type=Path)
    s.add_argument('segments', type=Path)
    s.add_argument('output', type=Path)
    l = subs.add_parser('localize')
    l.add_argument('bag', type=Path)
    l.add_argument('map', type=Path)
    l.add_argument('output', type=Path)
    l.add_argument('--stationary', action='store_true')
    l.add_argument('--record-load', action='store_true', help='capture host vmstat samples during replay')
    s = subs.add_parser('score')
    s.add_argument('output', type=Path)
    s.add_argument('truth', type=Path)
    s = subs.add_parser('duplicate-map')
    s.add_argument('map', type=Path)
    s.add_argument('output', type=Path)
    s = subs.add_parser('check-ambiguity')
    s.add_argument('run', type=Path)
    s = subs.add_parser('coverage')
    for name in ('bag', 'map', 'track', 'evidence', 'output'):
        s.add_argument(name, type=Path)
    args = parser.parse_args()
    if args.action == 'split':
        split(args.bag.resolve(), args.output.resolve())
    elif args.action == 'verify-inputs':
        verify_inputs(args.bag.resolve(), args.segments.resolve(), args.output.resolve())
    elif args.action == 'localize':
        raise SystemExit(localize(args.bag.resolve(), args.map.resolve(), args.output.resolve(),
                                  args.stationary, args.record_load))
    elif args.action == 'score':
        score(args.output.resolve(), args.truth.resolve())
    elif args.action == 'duplicate-map':
        duplicate_map(args.map, args.output)
    elif args.action == 'check-ambiguity':
        raise SystemExit(check_ambiguity(args.run))
    else:
        scan_coverage(args.bag, args.map, args.track, args.evidence, args.output)
