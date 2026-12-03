"""Compare the sealed legacy NCD map with the same map scored at bound sensor times."""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np

import ncd_common as c
import ncd_easy as easy
import ncd_loop_repair as repair
import ncd_loop_study as loops
import score_accuracy_ncd as scoring


def compare(study, capture, historical, output):
    source, receipt, manifest = repair.truths(study)
    graph = capture/'combined'
    seal = c.read_json(capture/'capture.json')
    if seal['source_hash'] != c.sha(source/'replay.json'):
        raise ValueError('different source capture')
    truth = scoring.truth_for(manifest, 'easy')
    split = manifest['split_ns']
    c.new_dir(output)
    for name in ('map_anchors.txt','graph_edges.csv','optimized_map.pcd','backend_summary.json',
                 'graph_snapshot.txt','optimized_trajectory.tum'):
        path = scoring.checked(capture,seal,'combined/'+name)
        (output/name).symlink_to(path.resolve())
    for i in range(len(loops.snapshot_nodes(source/'graph_snapshot.txt'))):
        scoring.checked(source,receipt,'submaps/%d.pcd'%i)
    (output/'submaps').symlink_to((source/'submaps').resolve(),target_is_directory=True)
    loops.write_anchor_table(output,source,receipt)
    track = c.read_tum(graph/'optimized_trajectory.tum')
    base,_ = scoring.sensor_capture(study,'base')
    grid = c.read_tum(base/'raw_trajectory.tum').times
    axis = scoring.paired_report({'map':track},truth,grid,split)['variants']['map']['holdout']
    original, precise = [easy.freeze_labels(output,truth,split,p) for p in ('legacy','precise')]
    reference = c.read_json(historical)['combined']
    second=[int(row['query']) for row in reference['loops']['queries']]
    first=sorted(set(range(original['backend']['submaps']))-set(second))
    scores = [easy.score_graph(output,labels,easy.coverage(track,truth,split)['ok'],(first,second))
              for labels in (original,precise)]
    for key,expected in reference['loops'].items() if original['roster_ok'] else ():
        actual=scores[0][key]
        if key=='edges':
            if len(actual)!=len(expected): raise ValueError('changed legacy edge count')
            for left,right in zip(actual,expected):
                if any(left[k]!=right[k] for k in ('a','b','correct','place')) or (
                        left['pose_error'] is None and right['pose_error'] is not None) or (
                        left['pose_error'] is not None and (right['pose_error'] is None or
                        not np.allclose(left['pose_error'],right['pose_error'],rtol=0,atol=1e-9))):
                    raise ValueError('changed sealed edge '+str(left))
        elif json.loads(json.dumps(actual))!=expected:
            raise ValueError('changed sealed legacy score field '+key)
    official = c.align_easy(track,truth,split)['holdout_p95']
    if not np.allclose(official,reference['official_p95'],atol=1e-10,rtol=0):
        raise ValueError('legacy map alignment differs from sealed baseline')
    def pair_map(labels):
        return {(p['a'],p['b']):p['label'] for p in labels['pairs']}
    old,new = pair_map(original),pair_map(precise)
    diffs = [dict(a=a,b=b,legacy=old.get((a,b)),precise=new.get((a,b)))
             for a,b in sorted(old.keys()|new.keys()) if old.get((a,b))!=new.get((a,b))]
    stamps=precise['stamp_records']
    offsets=[abs(r['stamp_ns']-r['legacy_ns']) for r in stamps]
    qs=[{r['query']:r for r in s['queries']} for s in scores]
    roster_changes=[dict(query=i,legacy=qs[0].get(i),precise=qs[1].get(i))
                    for i in sorted(qs[0].keys()|qs[1].keys()) if qs[0].get(i)!=qs[1].get(i)]
    result=dict(protocol='ncd_anchor_comparison_v2',frozen_map_sha256=c.sha(graph/'optimized_map.pcd'),
                input_hashes={name:c.sha(path) for name,path in
                              [('legacy_scores',historical),('graph_receipt',capture/'capture.json'),
                               ('sensor_receipt',source/'replay.json'),('anchor_table',output/'submaps.csv'),
                               ('camera',source/'camera.csv'),('snapshot',source/'graph_snapshot.txt')]},
                frame='imu',T_base_imu=manifest['T_base_imu'],time_sources=Counter(r['source'] for r in stamps),
                precision={'cam0_header':'integer ns with rounded configured correction',
                           'graph_snapshot_double':'double epoch seconds converted once'},
                paired=len(stamps),errors=precise['anchor_errors'],records=stamps,
                max_abs_time_delta_ns=max(offsets,default=None),
                changed_pairs=diffs,changed_queries=roster_changes,
                legacy_reproduced=bool(original['roster_ok']),frozen_laps={'first':first,'second':second},
                changed_split_membership=[r['id'] for r in stamps if (r['legacy_ns']<split)!=(r['stamp_ns']<split)],
                legacy=dict(loops=scores[0],holdout=axis,official_p95=official),
                precise=dict(loops=scores[1],holdout=axis,official_p95=official),
                grid_source='unchanged trajectory event times; only submap labels depend on anchor times')
    c.write_json(output/'score.json',result)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('study','capture','historical','output'):
        p.add_argument('--'+key,required=True,type=Path)
    args=p.parse_args()
    compare(*(getattr(args,key).resolve() for key in ('study','capture','historical','output')))
