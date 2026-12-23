"""Replay and independently score NCD BTC retrieval on sealed sensor submaps."""
import argparse
import csv
import subprocess
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

import accuracy_ncd as accuracy
import ncd_common as c
import ncd_easy as easy
import score_accuracy_ncd as scorer

ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / 'devel/lib/sa_livo/ncd_btc_replay'
VARIANTS = {'original': 0.70, 'similarity_060': 0.60}


def csv_rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def complete_legacy_roster(rows,summary,count):
    return (summary.get('finished') is True and summary.get('skipped_frames')==0 and
            summary.get('submaps')==count and len(rows)==count and
            {int(r['id']) for r in rows}==set(range(count)))


def bound_nodes(folder,receipt,nodes):
    """Bind retrieval eligibility to each original PCD, retaining every graph node."""
    files=receipt['files']
    rows=csv_rows(scorer.checked(folder,receipt,'submaps.csv')) if 'submaps.csv' in files else None
    if rows is not None and [int(r['id']) for r in rows]!=list(range(len(nodes))):
        raise ValueError('cloud integrity roster mismatch')
    summary=(c.read_json(scorer.checked(folder,receipt,'backend_summary.json'))
             if 'backend_summary.json' in files else {})
    all_complete=rows is not None and complete_legacy_roster(rows,summary,len(nodes))
    result=[]
    for i,node in enumerate(nodes):
        file=scorer.checked(folder,receipt,'submaps/%d.pcd'%i)
        if node['id']!=i or Path(node['cloud'])!=file:
            raise ValueError('cloud integrity bound to a different PCD')
        row=rows[i] if rows is not None else {}
        status={'1':True,'0':False,'':None}.get(row.get('cloud_complete','1' if all_complete else ''))
        result.append(dict(node,cloud_complete=status))
    return result


def score_retrieval(rows, traces, min_triangles=6):
    if set(traces) != set(rows):
        raise ValueError('retrieval roster differs from frozen scoring roster')
    counts = dict(planned=len(rows), known_opportunities=0, unknown_opportunities=0,
                  rough_true=0, first_true=0, triangles_true=0, geometry_true=0)
    failures = Counter()
    for query, labels in rows.items():
        targets, best, triangles, geometry, stage = traces[query]
        positive = {i for i, label in labels.items() if label is True}
        counts['known_opportunities'] += bool(positive)
        counts['unknown_opportunities'] += not positive and None in labels.values()
        counts['rough_true'] += bool(positive.intersection(targets))
        counts['first_true'] += best in positive
        counts['triangles_true'] += best in positive and triangles >= min_triangles
        counts['geometry_true'] += best in positive and geometry
        if best < 0:
            failures[stage] += 1
    return dict(counts, no_candidate=dict(failures))


def frozen_capture(root):
    protocol = accuracy.read_protocol(root)
    folder, receipt = scorer.sensor_capture(root, 'weighted')
    evidence = root / 'scored/evidence.json'
    bound = c.read_json(evidence)['files']
    # The stage-one index pins the original capture receipts and all input hashes.
    if str(folder/'replay.json') not in bound or bound[str(folder/'replay.json')] != c.sha(folder/'replay.json'):
        raise ValueError('original capture differs from frozen evidence')
    return protocol, folder, receipt


def capture(root, dest):
    protocol, folder, receipt = frozen_capture(root)
    c.new_dir(dest)
    params = receipt['params']
    loop = '/laserMapping/loop_closure/'
    config = Path(params[loop+'btc_config'])
    manifest_path = Path(protocol['run'])/'manifest.json'
    if c.sha(manifest_path) != protocol['dependencies'][str(manifest_path)] or c.sha(config) != c.read_json(manifest_path)['files'][str(config)]:
        raise ValueError('changed BTC configuration or run manifest')
    snapshot = scorer.checked(folder, receipt, 'graph_snapshot.txt')
    with snapshot.open() as stream:
        count, _ = map(int, next(stream).split())
        nodes = []
        for i in range(count):
            stamp = float(next(stream).split()[0])
            path = scorer.checked(folder, receipt, 'submaps/%d.pcd' % i)
            nodes.append(dict(id=i, stamp=stamp, cloud=str(path)))
    software = [BINARY, ROOT/'devel/lib/libbtc_core.so', ROOT/'devel/lib/libloop_geometry.so',
                ROOT/'src/btc_descriptor/src/btc.cpp', ROOT/'src/sa_livo/tools/ncd/ncd_btc_replay.cpp',
                Path(__file__).resolve()]
    bindings = {str(p): c.sha(p) for p in [config, folder/'replay.json', *software]}
    plan = {key: params[loop+key] for key in ('min_btc_score','exclusion_seconds','radius','min_overlap',
                                              'max_rmse','min_eigen_ratio','min_triangles')}
    plan.update(nodes=bound_nodes(folder,receipt,nodes), config=str(config))
    index = {}
    for variant, similarity in VARIANTS.items():
        file = dest/(variant+'.json')
        c.write_json(file, dict(plan, similarity=similarity))
        with (dest/(variant+'.log')).open('w') as log:
            subprocess.run([str(BINARY), str(file), str(dest/variant)], stdout=log,
                           stderr=subprocess.STDOUT, check=True)
        for p in (file, dest/variant/'queries.csv', dest/variant/'candidates.csv'):
            index[str(p.relative_to(dest))] = c.sha(p)
    c.write_json(dest/'capture.json', dict(bindings=bindings, files=index, capture=str(folder)))


def check_seal(dest, folder, sealed):
    if str(folder) != sealed['capture'] or sealed['bindings'].get(str(folder/'replay.json')) != c.sha(folder/'replay.json'):
        raise ValueError('incorrect source capture')
    required = {name + suffix for name in VARIANTS for suffix in ('.json','/queries.csv','/candidates.csv')}
    if set(sealed['files']) != required:
        raise ValueError('incomplete BTC evidence roster')
    for file, digest in sealed['files'].items():
        if c.sha(dest/file) != digest:
            raise ValueError('changed BTC replay evidence: '+file)


def score(root, dest, output, labels=None):
    protocol, folder, receipt = frozen_capture(root)
    check_seal(dest, folder, c.read_json(dest/'capture.json'))
    manifest_path = Path(protocol['run'])/'manifest.json'
    if c.sha(manifest_path) != protocol['dependencies'][str(manifest_path)]:
        raise ValueError('changed run manifest')
    manifest = c.read_json(manifest_path)
    truth = scorer.truth_for(manifest,'easy')
    for name in ('submaps.csv','backend_summary.json','loops.csv','graph_edges.csv'):
        scorer.checked(folder, receipt, name)
    for name in receipt['files']:
        if name.startswith('submaps/'):
            scorer.checked(folder, receipt, name)
    if labels is None:
        labels = easy.freeze_labels(folder, truth, manifest['split_ns'])
    if not labels['roster_ok']:
        raise ValueError('incomplete sensor roster')
    nodes = dict(labels['nodes'])
    split = labels['split_ns']
    rows = {i:{} for i,stamp in nodes.items() if stamp >= split}
    for pair in labels['pairs']:
        if pair['b'] in rows and nodes[pair['a']] < split:
            rows[pair['b']][pair['a']] = pair['label']
    original = {int(r['source']):int(r['target']) for r in csv_rows(folder/'loops.csv')}
    report = {}
    for variant in VARIANTS:
        candidates = defaultdict(list)
        for r in csv_rows(dest/variant/'candidates.csv'):
            candidates[int(r['id'])].append(int(r['target']))
        traces, diagnostic, differences = {}, [], []
        for r in csv_rows(dest/variant/'queries.csv'):
            i,j = int(r['id']),int(r['target'])
            if i not in rows:
                continue
            if i in traces:
                raise ValueError('duplicate retrieval query')
            if original.get(i) != j:
                differences.append(i)
            geometry = bool(int(r['geometry']))
            traces[i] = candidates[i], j, int(r['triangles']), geometry, r['stage']
            delta = None
            if geometry and labels['anchors'].get(str(j)) is not None and labels['anchors'].get(str(i)) is not None:
                fitted = c.pose([float(r[k]) for k in ('tx','ty','tz')], [float(r[k]) for k in ('qx','qy','qz','qw')])
                delta = c.errors(np.linalg.inv(labels['anchors'][str(j)]) @ labels['anchors'][str(i)], fitted)
            diagnostic.append(dict(query=i, target=j, place=rows[i].get(j), reason=r['reason'],
                                   pose_error=delta, source_stage=r['stage']))
        result = score_retrieval(rows, traces, c.read_json(dest/(variant+'.json'))['min_triangles'])
        result.update(queries=diagnostic, reference_geometry_correct=sum(
            x['place'] is True and x['pose_error'] is not None and x['pose_error'][0] <= .5
            and x['pose_error'][1] <= 5 for x in diagnostic))
        if variant == 'original':
            result['original_target_mismatches'] = differences
        report[variant] = result
    c.new_dir(output)
    c.write_json(output/'retrieval.json',report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('capture','score'))
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.stage == 'score':
        if not args.output: parser.error('score requires --output')
        score(args.study.resolve(), args.capture.resolve(), args.output.resolve())
    else:
        capture(args.study.resolve(), args.capture.resolve())


if __name__ == '__main__':
    main()
