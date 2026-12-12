#!/usr/bin/python3
"""Score Hawkins return-trip and full-history loops against reference geometry."""
import argparse
from collections import Counter, defaultdict
import csv
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))
import ncd_common as c
import ncd_easy as easy

REFERENCE = ROOT / 'bag/SubT_MRS_Hawkins_Long_Corridor_RC/ground_truth_path.csv'
MAX_GAP_NS = 300_000_000  # Nominal Hawkins reference period is 201.7 ms.


class Reference(c.Trajectory):
    def __init__(self, path):
        stamps, poses = [], []
        with path.open() as stream:
            for row in csv.DictReader(stream):
                stamps.append(int(row['timestamp']))
                xyz = [float(row['p_w_b_' + k]) for k in 'xyz']
                quat = [float(row['q_w_b_' + k]) for k in 'xyzw']
                poses.append(c.pose(xyz, quat))
        super().__init__(stamps, poses)
        xyz = self.poses[:, :3, 3]
        self.radius = np.linalg.norm(xyz - xyz[0], axis=1)
        self.split = int(self.times[np.argmax(self.radius)])
        self.slerp = Slerp((self.times - self.times[0]) / c.NS,
                           Rotation.from_matrix(self.poses[:, :3, :3]))

    def at(self, stamp):
        i = int(np.searchsorted(self.times, stamp))
        if i < len(self.times) and self.times[i] == stamp:
            return self.poses[i]
        if i == 0 or i == len(self.times):
            return None
        lo, hi = self.times[i-1:i+1]
        if hi - lo > MAX_GAP_NS:
            return None
        alpha = (stamp - lo) / (hi - lo)
        result = np.eye(4)
        result[:3, :3] = self.slerp((stamp - self.times[0]) / c.NS).as_matrix()
        result[:3, 3] = (1-alpha)*self.poses[i-1, :3, 3] + alpha*self.poses[i, :3, 3]
        return result


def table(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def stats(values):
    if not len(values):
        return None
    a = np.asarray(values, dtype=float)
    return dict(n=len(a), mean=float(a.mean()), median=float(np.median(a)),
                p95=float(np.percentile(a, 95)), max=float(a.max()),
                rmse=float(np.sqrt(np.mean(a*a))))


def trajectories(folder, truth):
    tracks = {k: c.read_tum(folder / (k + '_trajectory.tum')) for k in ('raw', 'optimized')}
    t = tracks['raw'].times
    if not np.array_equal(t, tracks['optimized'].times):
        raise ValueError('raw and optimized trajectories must cover the same frontend snapshots')
    result = dict(frames=len(t), coverage=easy.coverage(tracks['raw'], truth, truth.split))
    matched = [(i, truth.at(stamp)) for i, stamp in enumerate(t)]
    matched = [(i, p) for i, p in matched if p is not None]
    result['associated'] = len(matched)
    if len(matched) < 3:
        return dict(result, reason='insufficient reference associations')
    indices, ref = zip(*matched)
    ref = np.asarray(ref)
    result['associated_range_ns'] = [int(t[indices[0]]), int(t[indices[-1]])]
    for name, track in tracks.items():
        est = track.poses[list(indices)]
        transform = c.rigid(c.fit_rigid(est[:, :3, 3], ref[:, :3, 3]))
        aligned = transform @ est
        position = np.linalg.norm(aligned[:, :3, 3] - ref[:, :3, 3], axis=1)
        angle = np.degrees((Rotation.from_matrix(ref[:, :3, :3]).inv() *
                            Rotation.from_matrix(aligned[:, :3, :3])).magnitude())
        endpoint = c.errors(np.linalg.inv(ref[0]) @ ref[-1], np.linalg.inv(est[0]) @ est[-1])
        result[name] = dict(T_reference_map=transform.tolist(), translation_m=stats(position),
                            rotation_deg=stats(angle), endpoint_relative_error_m_deg=endpoint)
    return result


def ground_truth(folder, truth):
    # Derive labels before opening graph_edges.csv or loops.csv. The IMU-frame
    # anchor clouds, precise stamps and reference poses suffice to label pairs.
    labels = easy.freeze_labels(folder, truth, truth.split, 'precise')
    incomplete = {int(r['id']) for r in table(folder / 'submaps.csv')
                  if r.get('cloud_complete', '1') != '1'}
    labels['incomplete_submaps'] = sorted(incomplete)
    labels['roster_ok'] = bool(labels['roster_ok'] and not incomplete)
    stamps = dict(labels['nodes'])
    for pair in labels['pairs']:
        a, b = pair['a'], pair['b']
        pa, pb = (labels['anchors'][str(i)] for i in (a, b))
        pair['gap_s'] = (stamps[b] - stamps[a]) / c.NS
        if pa is not None and pb is not None:
            pair['distance_m'] = float(np.linalg.norm(np.asarray(pa)[:3, 3] - np.asarray(pb)[:3, 3]))
        if 'overlap' in pair and (a in incomplete or b in incomplete):
            pair.update(label=None, reason='incomplete submap')
    return labels


def query_scores(labels, graph, cross, radius=8):
    """Each query contributes at most one hit, even with several correct edges."""
    split = labels['split_ns']
    stamps = dict(labels['nodes'])
    rows = {b: {} for b, stamp in stamps.items() if not cross or stamp >= split}
    for p in labels['pairs']:
        a, b = p['a'], p['b']
        if b not in rows or (cross and stamps[a] >= split):
            continue
        # Match the backend's exclusion convention. An exact 30 s gap is eligible.
        if stamps[b] - stamps[a] >= 30*c.NS:
            rows[b][a] = False if p.get('distance_m', 0) > radius else p['label']
    edges = []
    for e in graph['edges']:
        a, b = e['a'], e['b']
        if not cross or stamps[a] < split <= stamps[b]:
            ok = e['correct'] if rows[b].get(a) is not False else False
            edges.append((a, b, ok))
    result = easy.count_queries(rows, edges, graph['graph_complete'], labels['roster_ok'],
                                graph['trajectory_coverage_ok'])
    result['with_temporal_history'] = sum(bool(v) for v in rows.values())
    result['positive_pairs'] = sum(p is True for row in rows.values() for p in row.values())
    result['unique_edges'] = len(edges)
    result['precision_denominator'] = result['correct_edges'] + result['wrong_edges']
    return result


def diagnostics(folder, output, labels, graph, scores):
    pair_index = {(p['a'], p['b']): p for p in labels['pairs']}
    edge_index = {(p['a'], p['b']): p for p in graph['edges']}
    rows = table(folder / 'loops.csv')
    candidates = defaultdict(set)
    reasons = Counter()
    with (output / 'candidates.csv').open('w', newline='') as f:
        keys = ['source', 'target', 'reason', 'accepted', 'btc_score', 'triangles',
                'btc','nearest','geometry3d','btc_tracking','geometry_verified',
                'forward_cells','reverse_cells','independent_verified',
                'gap_s', 'distance_m', 'overlap', 'label', 'final_edge', 'correct', 'pose_error']
        writer = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        writer.writeheader()
        for r in rows:
            a, b = int(r['target']), int(r['source'])
            reasons[r['reason']] += 1
            if a >= 0:
                candidates[b].add(a)
            p = pair_index.get((a, b), {})
            edge = edge_index.get((a, b), {})
            writer.writerow(dict(p, **r, final_edge=bool(edge), correct=edge.get('correct'),
                                 pose_error=edge.get('pose_error')))
    details = {}
    for name, score in scores.items():
        queries = score.pop('queries')
        for q in queries:
            b = q['query']
            q['stamp_ns'] = dict(labels['nodes'])[b]
            q['logged_revisit_targets'] = sorted(candidates[b].intersection(q['eligible_targets']))
            q['correct_targets'] = [a for a in q['eligible_targets']
                                    if edge_index.get((a, b), {}).get('correct')]
        score['queries_with_logged_revisit'] = sum(bool(q['logged_revisit_targets']) for q in queries)
        details[name] = queries
    c.write_json(output / 'queries.json', details)
    c.write_json(output / 'edges.json', graph['edges'])
    result = dict(event_counts=dict(reasons), unique_candidate_pairs=sum(map(len, candidates.values())),
                  queries_with_candidates=sum(bool(x) for x in candidates.values()))
    if rows and 'btc' in rows[0]:
        result['sources']=source_counts(rows,edge_index)
    if (folder / 'backend_timing.csv').is_file():
        timing = table(folder / 'backend_timing.csv')
        keys = ('extraction_ms', 'query_ms', 'verification_ms', 'optimization_ms')
        result['timing_per_submap'] = {k: stats([float(r[k]) for r in timing]) for k in keys}
        result['timing_per_submap']['sum_stages_ms'] = stats(
            [sum(float(r[k]) for k in keys) for r in timing])
    return result


def source_counts(rows, edge_index):
    """A merged edge can have multiple proposers, each counted once per pair."""
    counts={}
    for label in ('btc','nearest','geometry3d','btc_tracking'):
        pairs=set()
        accepted=set()
        for r in rows:
            pair=int(r['target']),int(r['source'])
            if pair[0]<0 or r[label]!='1':
                continue
            pairs.add(pair)
            if r['accepted']=='1':
                accepted.add(pair)
        finals=accepted.intersection(edge_index)
        good={edge for edge in finals if edge_index[edge]['correct'] is True}
        counts[label]=dict(proposed=len(pairs),final=len(finals),correct=len(good),
                           correct_queries=len({b for _,b in good}))
    return counts


def run(folder, output, path):
    truth = Reference(path)
    labels = ground_truth(folder, truth)
    c.write_json(output / 'labels.json', labels)
    metrics = dict(mapping=str(folder.resolve()), backend=labels['backend'],
                   reference=dict(path=str(path.resolve()), sha256=c.sha(path), count=len(truth.times),
                                  max_gap_s=float(np.max(np.diff(truth.times))/c.NS),
                                  split_ns=truth.split, split_from_start_s=float((truth.split-truth.times[0])/c.NS),
                                  max_distance_m=float(truth.radius.max()),
                                  note='Reference body assumed coincident with IMU. Extrinsic unverified.'),
                   protocol=dict(min_gap_s=30, max_distance_m=8, voxel_m=.2, neighbor_m=.4,
                                 bidirectional_min_overlap=.35, max_translation_m=.5, max_rotation_deg=5,
                                 interpolation='linear + SLERP, maximum bracket 0.30 s, no extrapolation',
                                 split='farthest reference sample from first position',
                                 edge='inverse(T_world_a) @ T_world_b, a earlier than b',
                                 trajectory='raw and optimized from one run, individual scale-fixed SE3 fits'))
    if not labels['nodes'] or not any(v is not None for v in labels['anchors'].values()):
        return dict(metrics, status='INSUFFICIENT', reason='no reference-associated submap anchors',
                    precision=None, recall=None)
    try:
        tracks = trajectories(folder, truth)
    except (OSError, ValueError, np.linalg.LinAlgError) as exc:
        tracks = dict(reason=str(exc))
    metrics['trajectory'] = tracks
    covered = tracks.get('coverage', {}).get('ok', False) and tracks.get('associated', 0) >= 3
    graph = easy.score_graph(folder, labels, covered)
    metrics['graph_issues'] = graph['export_errors'] + graph['anchor_errors']
    metrics['unassociated_anchors'] = [k for k, v in labels['anchors'].items() if v is None]
    metrics['strict_relative_pose_only'] = {
        'compared': sum(e['pose_error'] is not None for e in graph['edges']),
        'within_0.2m_3deg': sum(e['pose_error'] is not None and e['pose_error'][0] <= .2
                               and e['pose_error'][1] <= 3. for e in graph['edges'])}
    scores = {name: query_scores(labels, graph, cross)
              for name, cross in [('all_history', False), ('return_vs_outbound', True)]}
    for name, score in scores.items():
        score['distance_sensitivity'] = {}
        for radius in (2, 5):
            alt = query_scores(labels, graph, name == 'return_vs_outbound', radius)
            score['distance_sensitivity'][str(radius) + 'm'] = {
                k: alt[k] for k in ('P', 'H', 'U', 'V', 'recall', 'precision')}
    metrics['diagnostics'] = diagnostics(folder, output, labels, graph, scores)
    metrics.update(scores)
    metrics['status'] = 'SCORED' if graph['graph_complete'] and labels['roster_ok'] else 'INCOMPLETE'
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mapping', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--reference', type=Path, default=REFERENCE)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        parser.error('choose an empty score directory')
    try:
        result = run(args.mapping, args.output, args.reference)
    except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
        result = dict(status='INSUFFICIENT', reason=str(exc), precision=None, recall=None)
    c.write_json(args.output / 'metrics.json', result)
    print(result['status'], result.get('reason', ''), args.output / 'metrics.json')
    for key in ('all_history', 'return_vs_outbound'):
        if key in result:
            print(key, {k: result[key][k] for k in ('P', 'H', 'U', 'V', 'precision', 'recall')})
    return 0 if result['status'] == 'SCORED' else 2


if __name__ == '__main__':
    sys.exit(main())
