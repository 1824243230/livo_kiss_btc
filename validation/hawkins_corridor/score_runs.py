"""Score the 1x external replays and the no-loop control. No pose fitting on test data."""
from collections import Counter
from pathlib import Path
import json
import sys
import re
import numpy as np
from prepare import HERE, ROOT, read
from score_loop import Reference, REFERENCE, c, stats, table
import ncd_medium as medium

def aligned(file, truth):
    tr=c.read_tum(file)
    keep=[(p,truth.at(t)) for t,p in zip(tr.times,tr.poses)]
    keep=[(p,g) for p,g in keep if g is not None]
    est,ref=map(np.array,zip(*keep))
    T=c.fit_rigid(est[:,:3,3],ref[:,:3,3])
    residual=np.array([c.errors(g,T@p) for p,g in keep])
    return dict(T_reference_map=T.tolist(),samples=len(keep),first_ns=int(tr.times[0]),last_ns=int(tr.times[-1]),
        translation_m=stats(residual[:,0]),rotation_deg=stats(residual[:,1]),
        endpoint_relative_error_m_deg=c.errors(np.linalg.inv(ref[0])@ref[-1],np.linalg.inv(est[0])@est[-1]))

def score_loc(name,truth,T,prior_id):
    path=HERE/'localization'/name
    settings=c.read_json(path/'manifest.json')
    req=c.read_json(path/'request.json')
    cap=c.read_json(path/'capture.json')
    params=c.read_json(path/'params.json')
    assert params['/laserMapping/localization/motion_query']==req['motion_query']
    assert params['/laserMapping/localization/enabled'] and not params['/laserMapping/loop_closure/enabled']
    assert req['map']==prior_id and cap['begin']>truth.split/c.NS
    records=[json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]
    times=[(r['wall'],r['kind'],r.get('value',0)) for r in records if r['kind'] in ('clock','resume','pause','end')]
    clock_error=medium.clock_issue(cap['sim_time'],cap['begin'],cap['end'],cap['wait_s'],times,records[-1]['wall'])
    inputs={k:[r['ns'] for r in records if r['kind']==k] for k in settings['profile']}
    observed={settings['profile'][k]:len(v) for k,v in inputs.items()}
    assert all(np.all(np.diff(v)>0) for v in inputs.values())
    progress=[r for r in records if r['kind']=='progress']
    status=[r for r in records if r['kind']=='status']
    assert set(r['map_version'] for r in status)=={prior_id['version']}
    poses=[r for r in records if r['kind']=='pose']
    assert all(r['frame']=='map' for r in poses)
    assert progress and {r['epoch'] for r in progress}=={0}
    t0=progress[0]['ns']
    samples=[(r['ns'],0,c.pose(r['xyz'],r['quat'])) for r in poses]
    def err(t,p):
        g=truth.at(t)
        return None if g is None else c.errors(g,T@p)
    metrics=medium.score_tracking(progress,samples,err)
    state_changes=[]
    for r in progress:
        if not state_changes or r['state']!=state_changes[-1]['state']:
            state_changes.append(dict(seconds=(r['ns']-t0)/c.NS,state=r['state'],valid=r['valid']))
    counts=Counter(r['state'] for r in progress)
    queries=[]
    for q in sorted((path/'queries').glob('*.yaml'),key=lambda p:int(p.stem)):
        s=read(q)
        queries.append(dict(id=int(q.stem),start_s=s['launch_stamp']-t0/c.NS,sha256=c.sha(q.with_suffix('.pcd'))))
    if clock_error or not cap['complete'] or req['input_counts']!=observed:
        metrics.update(verdict='INSUFFICIENT',reason=clock_error or cap.get('error','sensor count mismatch'))
    log=(path/'launch.log').read_text(errors='replace')
    prepare=re.search(r'map preparation: ([.0-9]+) s',log)
    return dict(start_s=req['start_s'],motion_query=req['motion_query'],capture=cap,clock_error=clock_error,
        counts_match=observed==req['input_counts'],observed=observed,progress_frames=len(progress),
        valid_progress=sum(r['valid'] for r in progress),state_counts=dict(counts),state_changes=state_changes,
        queries=queries,pose_messages=len(poses),metrics=metrics,last_reason=status[-1]['reason'],
        first_processed_s=(t0-int(truth.times[0]))/c.NS,
        map_preparation_s=float(prepare[1]) if prepare else None,status_reasons=dict(Counter(r['reason'] for r in status)))

def main():
    truth=Reference(REFERENCE)
    prior=HERE/'outbound/mapping/optimized_map.pcd'
    prior_id=c.map_identity(prior,'hawkins_vlp16_mei')
    alignment=aligned(prior.parent/'optimized_trajectory.tum',truth)
    assert alignment['last_ns']<truth.split
    plans=c.read_json(HERE/'plans.json')
    results={}
    for name in plans:
        if not (HERE/'localization'/name/'capture.json').is_file(): continue
        r=score_loc(name,truth,np.asarray(alignment['T_reference_map']),prior_id)
        results[name]=r
        print(name,r['metrics']['verdict'],r['counts_match'],len(r['queries']),r['pose_messages'],r['state_counts'],r['last_reason'])
    full=HERE/'full/mapping'
    off=HERE/'off/mapping/raw_trajectory.tum'
    ctrl=aligned(off,truth)
    ctrl.update(identical_frontend=c.sha(off)==c.sha(full/'raw_trajectory.tum'))
    metrics=c.read_json(HERE/'full/loop_score/metrics.json')
    diag=c.read_json(HERE/'full/btc_replay/diagnostic.json')
    summary=dict(reference_length_m=float(np.linalg.norm(np.diff(truth.poses[:,:3,3],axis=0),axis=1).sum()),
        loop=metrics,btc_replay=diag,off=ctrl,prior_identity=prior_id,outbound_map_fit=alignment,
        prior_note='SE3 is fit using outbound map poses only. Reference body assumed coincident with IMU. Absolute localization errors include map distortion.',
        protocol='External rosbag play 1x, fresh ROS master and node for each start, first correct TRACKING+valid within 30 s then 5 s continuous, 0.5 m/5 deg. No pose fitting on return.',
        localization=results,missing=sorted(set(plans)-set(results)))
    print('outbound fit',alignment['translation_m'],'loop-off',ctrl['translation_m'],'identical',ctrl['identical_frontend'])
    print('pending',summary['missing'])
    c.write_json(HERE/'results.json',summary)

if __name__=='__main__':main()
