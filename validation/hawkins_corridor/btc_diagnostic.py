"""Replay only the logged full-run submaps through the project's instrumented BTC retrieval."""
from prepare import HERE, ROOT, read
from pathlib import Path
from collections import Counter
import json, csv, subprocess, re

path=HERE/'full'
def rows(p):
    with p.open() as f: return list(csv.DictReader(f))

def main():
    args=read(path/'params.yaml')
    cfg={k.split('/')[-1]:v for k,v in args.items() if k.startswith('/laserMapping/loop_closure/')}
    config=Path(cfg['btc_config'])
    assert cfg['enabled'] and not cfg['dense_btc'] and not cfg['btc_common_axes'] and cfg['btc_side_tolerance']==-1.
    plan={k:cfg[k] for k in ('min_btc_score','exclusion_seconds','radius','min_overlap','max_rmse','min_eigen_ratio','min_triangles')}
    plan.update(config=str(config),similarity=cfg['btc_similarity'] if cfg['btc_similarity']>0 else float(
        re.search(r'^similarity_threshold:\s*([\d.]+)',config.read_text(),re.M)[1]))
    plan['nodes']=[dict(id=int(r['id']),stamp=int(r['stamp_ns'])/1e9,
        cloud=str(path/'mapping/submaps'/(r['id']+'.pcd')),cloud_complete=bool(int(r['cloud_complete'])))
        for r in rows(path/'mapping/submaps.csv')]
    p=path/'btc_plan.json'
    p.write_text(json.dumps(plan,indent=2)+'\n')
    out=path/'btc_replay'
    subprocess.run([str(ROOT/'devel/lib/sa_livo/ncd_btc_replay'),str(p),str(out)],check=True)
    trace=rows(out/'queries.csv')
    assert len(trace)==len(plan['nodes']) and all(r['reason']=='no_candidate' for r in trace)
    regions=json.loads((path/'loop_score/queries.json').read_text())['return_vs_outbound']
    ids={q['query'] for q in regions if q['opportunity']=='P'}
    stats={}
    for name,group in [('all',trace),('true_revisits',[r for r in trace if int(r['id']) in ids])]:
        stats[name]=dict(n=len(group),stages=dict(Counter(r['stage'] for r in group)),
                         max_votes=max(int(r['max_votes']) for r in group),
                         with_descriptors=sum(int(r['descriptors'])>0 for r in group))
    (out/'diagnostic.json').write_text(json.dumps(stats,indent=2)+'\n')
    print(stats)
if __name__=='__main__': main()
