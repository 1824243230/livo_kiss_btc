"""Audit retained Hawkins evidence. A consistent FAIL is a valid measurement."""
from collections import Counter, defaultdict
import json
import re

import numpy as np
import rosbag

from prepare import HERE, read
from score_loop import REFERENCE, Reference, c, easy, query_scores, stats, table, trajectories
from score_runs import summarize
import audit_sensor_input as sensor


def same(x, y, field):
    """Compare JSON and recomputed values, keeping integer nanoseconds exact."""
    if isinstance(x, dict):
        assert x.keys() == y.keys(), (field, x.keys() ^ y.keys())
        for key in x:
            same(x[key], y[key], f'{field}.{key}')
    elif isinstance(x, (list, tuple)):
        assert len(x) == len(y), field
        for i, (a, b) in enumerate(zip(x, y)):
            same(a, b, f'{field}[{i}]')
    elif isinstance(x, float):
        assert abs(x-y) < 1e-7, (field, x, y)
    else:
        assert x == y, (field, x, y)


def streams(log):
    data, camera = sensor.read_mapper(log)
    assert camera == dict(queued=data['camera']['count'], rate_filtered=0, queue_evictions=0), log
    assert all(v['count'] > 1 and v['first_ns'] < v['last_ns'] for v in data.values()), log
    return data


def check_slice(root, name, inputs, topics, truth, interval):
    info = c.read_json(root/'input'/f'{name}.json')
    assert (info['t0'], info['turn']) == (truth.times[0], truth.split), name
    assert info['requested_ns'] == list(interval), name
    assert info['count'] == {topics[k]: v['count'] for k, v in inputs.items()}, name
    first = min(v['first_ns'] for v in inputs.values())
    last = max(v['last_ns'] for v in inputs.values())
    assert info['recorded_ns'] == [first, last] and interval[0] <= first < last <= interval[1], name
    return first, last


def check_mapping(root, result, truth, topics):
    runs = {}
    for name in ('off', 'full', 'outbound'):
        log = root/name/'mapping.log'
        assert '[ DIRECT BAG ] finished:' in log.read_text(errors='replace'), log
        runs[name] = streams(log)
    assert runs['off'] == runs['full'], 'off/on sensor counts or timestamp hashes differ'
    decoded = c.read_json(root/'input/decoded.bag.json')
    normalized = re.search(r'Normalized lidar=(\d+) imu=(\d+) images=(\d+)',
                           (root/'rectify.log').read_text())
    counts = tuple(runs['full'][k]['count'] for k in ('lidar', 'imu', 'camera'))
    assert counts[:2] == (decoded['scans'], decoded['imus'])
    assert normalized and tuple(map(int, normalized.groups())) == counts
    check_slice(root, 'outbound', runs['outbound'], topics, truth, (0, truth.split-1))
    print('Off/on timestamp hashes agree. LiDAR, IMU, images', counts,
          'identical raw trajectories', result['off']['identical_frontend'])

    mapping, scores = root/'full/mapping', root/'full/loop_score'
    metrics = result['loop']
    assert metrics['status'] == 'SCORED' and not metrics['graph_issues']
    assert metrics['reference']['sha256'] == c.sha(REFERENCE)
    tracks = trajectories(mapping, truth)
    same(metrics['trajectory'], tracks, 'trajectory')
    assert tracks['coverage']['ok'] and tracks['associated'] == tracks['frames']
    backend = c.read_json(mapping/'backend_summary.json')
    assert backend == metrics['backend'] and backend['finished'] and backend['skipped_frames'] == 0
    assert backend['frames'] == tracks['frames']
    labels = c.read_json(scores/'labels.json')
    stamps = {int(row['id']): int(row['stamp_ns']) for row in table(mapping/'submaps.csv')}
    assert len(stamps) == backend['submaps'] and labels['split_ns'] == truth.split
    assert stamps == dict(labels['nodes']) and not metrics['unassociated_anchors']
    assert set(stamps) == {int(p.stem) for p in (mapping/'submaps').glob('*.pcd')}
    assert Counter(int(r['submap']) for r in table(mapping/'backend_timing.csv')) == Counter(stamps.keys())
    for i, t in stamps.items():
        np.testing.assert_allclose(labels['anchors'][str(i)], truth.at(t), rtol=0., atol=1e-8)
    edges = table(mapping/'graph_edges.csv')
    assert len(edges) == len(stamps)-1+backend['loop_edges']
    assert sum(int(e['loop']) for e in edges) == backend['loop_edges']
    graph = easy.score_graph(mapping, labels, tracks['coverage']['ok'])
    assert graph['graph_complete'] and graph['roster_complete']
    same(c.read_json(scores/'edges.json'), graph['edges'], 'loop edges')
    logged = table(mapping/'loops.csv')
    assert Counter(row['reason'] for row in logged) == metrics['diagnostics']['event_counts']
    candidates = {(int(r['target']), int(r['source'])) for r in logged if int(r['target']) >= 0}
    assert len(candidates) == metrics['diagnostics']['unique_candidate_pairs']
    queries = c.read_json(scores/'queries.json')
    for key in ('all_history', 'return_vs_outbound'):
        expected = query_scores(labels, graph, key == 'return_vs_outbound')
        rows = expected.pop('queries')
        same(expected, {k: metrics[key][k] for k in expected}, key)
        assert len(rows) == len(queries[key])
        for row, saved in zip(rows, queries[key]):
            q = row['query']
            same(row, {k: saved[k] for k in row}, f'{key}.{q}')
            assert saved['stamp_ns'] == stamps[q]
            matches = [a for a in row['eligible_targets'] if (a, q) in candidates]
            assert matches == saved['logged_revisit_targets']
        print(key, 'queries', len(rows), 'opportunities', expected['P'],
              'hits', expected['H'], 'edges', expected['unique_edges'], expected['verdict'])


def check_bag(path, events):
    """Match each ROS payload to the independently serialized observer fields."""
    seen = Counter()
    with rosbag.Bag(str(path/'evidence.bag')) as bag:
        for topic, msg, _ in bag.read_messages():
            kind = topic.rsplit('/', 1)[-1]
            assert topic == ('/clock' if kind == 'clock' else '/localization/'+kind)
            event = events[kind][seen[kind]]
            seen[kind] += 1
            if kind == 'clock':
                fields = dict(value=msg.clock.to_sec())
            elif kind == 'pose':
                xyz, q = msg.pose.pose.position, msg.pose.pose.orientation
                fields = dict(ns=msg.header.stamp.to_nsec(), frame=msg.header.frame_id,
                              xyz=[xyz.x, xyz.y, xyz.z], quat=[q.x, q.y, q.z, q.w])
                assert fields['frame'] == 'map' and np.isfinite(msg.pose.covariance).all()
                c.pose(fields['xyz'], fields['quat'])
            else:
                fields = dict(state=msg.state_name, valid=msg.valid, attempt=msg.attempt_id)
                if kind == 'status':
                    fields.update(ns=msg.source_stamp.to_nsec(), map_version=msg.map_version,
                                  reason=msg.reason, match_attempts=msg.attempts)
                else:
                    fields.update(ns=msg.header.stamp.to_nsec(), epoch=msg.epoch)
            assert fields == {k: event[k] for k in fields}, (path, kind, seen[kind])
    for kind in ('clock', 'progress', 'pose', 'status'):
        assert seen[kind] == len(events[kind]), (path, kind)


def check_pose_errors(events, trial, truth, prior):
    # Predict both expected poses in the map frame. The scorer instead moves
    # the published pose to the reference frame or the local anchor frame.
    progress = events['progress']
    times = np.array([p['ns'] for p in progress])
    transform, mapped, reference = prior
    residuals = dict(metrics=[], local_metrics=[])
    distances = []
    for row in events['pose']:
        stamp = row['ns']
        i = np.searchsorted(times, stamp, side='right') - 1
        if i < 0 or stamp > times[-1] or stamp-times[i] > c.NS//2:
            continue
        gt = truth.at(stamp)
        if not progress[i]['valid'] or progress[i]['state'] != 'TRACKING' or gt is None:
            continue
        pose = c.pose(row['xyz'], row['quat'])
        d = np.linalg.norm(reference[:, :3, 3] - gt[:3, 3], axis=1)
        j = np.argmin(d)
        distances.append(d[j])
        local = mapped[j] @ np.linalg.solve(reference[j], gt)
        residuals['metrics'].append(c.errors(transform @ gt, pose))
        residuals['local_metrics'].append(c.errors(local, pose))
    same(trial['local_metrics']['anchor_distance_m'], stats(distances), 'anchor distance')
    for key, errors in residuals.items():
        score = trial[key]
        assert len(errors) == score['sample_count'] == len(events['pose'])-score['unscorable']
        assert score['processed_duration_s'] >= 35
        same(score['translation_m'], stats([d for d, a in errors]), key+'.translation')
        same(score['rotation_deg'], stats([a for d, a in errors]), key+'.rotation')


def check_trial(root, name, plan, trial, truth, topics, prior, input_root=None):
    path = root/'localization'/name
    start, length, motion = plan
    assert (trial['start_s'], trial['motion_query']) == (start, motion), name
    cap = trial['capture']
    assert cap['complete'] and cap['sim_time'] and not trial['clock_error'], name
    assert c.read_json(path/'params.json')['/use_sim_time']
    inputs = streams(path/'launch.log')
    assert inputs == sensor.read_observer(path/'events.jsonl') and trial['counts_match'], name
    begin = int(truth.times[0]) + round(start*c.NS)
    first, last = check_slice(input_root or root, name, inputs, topics, truth, (begin, begin+round(length*c.NS)-1))
    assert first > truth.split and last-first >= (length-.1)*c.NS
    assert abs(first/c.NS-cap['begin']) < 1e-6 and abs(last/c.NS-cap['end']) < 1e-6
    events = defaultdict(list)
    with (path/'events.jsonl').open() as f:
        for line in f:
            event = json.loads(line)
            events[event['kind']].append(event)
    check_bag(path, events)
    progress = events['progress']
    assert all(first <= p['ns'] <= last for p in progress), name
    assert np.all(np.diff([p['ns'] for p in progress]) >= 0), name
    skew = (progress[-1]['ns']-inputs['lidar']['last_ns']) / c.NS
    assert abs(skew) <= .15 and abs(progress[-1]['ns']/c.NS-cap['last_progress']) < 1e-6, name
    # Generation IDs can skip values when collection restarts. A new
    # RELOCALIZING generation identifies a launch even after a successful reset.
    launches = {}
    for p in progress:
        if p['state'] == 'RELOCALIZING':
            launches.setdefault(p['attempt'], p['ns'])
    ids = [q['id'] for q in trial['queries']]
    assert ids == list(launches) and set(ids) == {int(p.stem) for p in (path/'queries').glob('*.pcd')}, name
    for i, ns in launches.items():
        meta = read(path/'queries'/f'{i}.yaml')
        assert abs(ns/c.NS-meta['launch_stamp']) < 1e-6 and meta['anchor_stamp'] <= meta['launch_stamp']
    check_pose_errors(events, trial, truth, prior)
    print(name, 'progress', len(progress), 'poses', len(events['pose']), 'queries', len(ids),
          'last progress minus lidar header (s)', round(skew, 6),
          'global', trial['metrics']['verdict'], 'local', trial['local_metrics']['verdict'])


def reference_poses(root, result, truth):
    track = c.read_tum(root/'outbound/mapping/optimized_trajectory.tum')
    pairs = [(p, truth.at(t)) for t, p in zip(track.times, track.poses)]
    mapped, reference = zip(*[(p, g) for p, g in pairs if g is not None])
    transform = np.linalg.inv(c.rigid(result['outbound_map_fit']['T_reference_map']))
    return transform, np.asarray(mapped), np.asarray(reference)


def check(root=HERE):
    if not __debug__:
        raise RuntimeError('Run Python with assertions enabled')
    result = c.read_json(root/'results.json')
    plans = c.read_json(root/'plans.json')
    assert not result['missing'] and set(result['localization']) == set(plans)
    same(result, summarize(root), 'results')
    truth = Reference(REFERENCE)
    cfg = read(root/'sensor.yaml')['common']
    topics = dict(lidar=cfg['lid_topic'], camera=cfg['img_topic'], imu=cfg['imu_topic'])
    check_mapping(root, result, truth, topics)
    prior = reference_poses(root, result, truth)
    for name, plan in plans.items():
        check_trial(root, name, plan, result['localization'][name], truth, topics, prior)
    print('Evidence checks complete.')


if __name__ == '__main__':
    check()
