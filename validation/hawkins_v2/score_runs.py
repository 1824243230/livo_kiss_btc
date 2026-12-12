"""Score 1x fixed-map replays. Both error definitions use only outbound map anchors."""
from collections import Counter
import json
import re
import numpy as np
from prepare import HERE, read
from score_loop import Reference, REFERENCE, c, stats
import ncd_medium as medium

def associated(file, truth):
    tr=c.read_tum(file)
    pairs=[(int(t),p,truth.at(t)) for t,p in zip(tr.times,tr.poses)]
    keep=[(t,p,g) for t,p,g in pairs if g is not None]
    if len(keep)<3:
        raise ValueError('insufficient reference associations for '+str(file))
    stamps,est,ref=map(np.array,zip(*keep))
    return tr, stamps, est, ref

def aligned(tr, stamps, est, ref):
    T=c.fit_rigid(est[:,:3,3],ref[:,:3,3])
    residual=np.array([c.errors(g,T@p) for p,g in zip(est,ref)])
    return dict(T_reference_map=T.tolist(),samples=len(stamps),first_ns=int(tr.times[0]),last_ns=int(tr.times[-1]),
        translation_m=stats(residual[:,0]),rotation_deg=stats(residual[:,1]),
        endpoint_relative_error_m_deg=c.errors(np.linalg.inv(ref[0])@ref[-1],np.linalg.inv(est[0])@est[-1]))

class Outbound:
    def __init__(self, file, truth):
        tr, self.stamps, self.poses, self.reference = associated(file, truth)
        if tr.times[-1] >= truth.split:
            raise ValueError('map trajectory contains return data')
        self.alignment = aligned(tr, self.stamps, self.poses, self.reference)
        self.transform = np.asarray(self.alignment['T_reference_map'])

    def nearest(self, reference):
        # Search in GT XYZ only. On an exact tie use the earlier outbound stamp.
        distance = np.linalg.norm(self.reference[:, :3, 3] - reference[:3, 3], axis=1)
        i = int(np.argmin(distance))
        return i, float(distance[i])

def score_poses(progress, samples, truth, prior):
    """Apply the same strict state, timing and accuracy gates to each residual."""
    def measure(local):
        errors, anchors = [], []
        def residual(t, pose):
            gt = truth.at(t)
            if gt is None:
                return None
            if local:
                i, distance = prior.nearest(gt)
                anchors.append((int(prior.stamps[i]), distance))
                error = c.errors(np.linalg.inv(prior.reference[i]) @ gt,
                                 np.linalg.inv(prior.poses[i]) @ pose)
            else:
                error = c.errors(gt, prior.transform @ pose)
            errors.append((t, *error))
            return error

        result = medium.score_tracking(progress, samples, residual)
        correct = [t for t,d,a in errors if d <= .5 and a <= 5]
        if correct:
            result['first_correct_s'] = (correct[0]-result['origin_ns'])/c.NS
        result.update(translation_m=stats([d for _, d, _ in errors]),
                      rotation_deg=stats([a for _, _, a in errors]),
                      within_tolerance_samples=len(errors)-len(result['false_fixes']))
        if errors:
            stamp, d, a = errors[0]
            result['first_pose'] = dict(ns=stamp, seconds=(stamp-result['origin_ns'])/c.NS,
                                        translation_m=d, rotation_deg=a)
        if local:
            result['anchor_distance_m'] = stats([distance for _, distance in anchors])
            if anchors:
                result['first_pose'].update(anchor_ns=anchors[0][0], anchor_distance_m=anchors[0][1])
        return result
    return measure(False), measure(True)

def tracking_windows(progress, samples):
    """Observed valid-pose intervals. This says nothing about pose accuracy."""
    observed = {(epoch,t) for t,epoch,_ in samples}
    intervals = []
    start = previous = None
    epoch = None
    for event in progress:
        t = event['ns']
        if not event['valid'] or event['state'] != 'TRACKING':
            start = None
            continue
        if (event['epoch'],t) not in observed:
            continue
        if start is None or epoch != event['epoch'] or t-previous > c.NS//2:
            start = t
            epoch = event['epoch']
            intervals.append(dict(start_s=(start-progress[0]['ns'])/c.NS, duration_s=0.))
        intervals[-1]['duration_s'] = (t-start)/c.NS
        previous = t
    return intervals


def score_loc(path,truth,prior,prior_id):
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
    metrics, local_metrics = score_poses(progress, samples, truth, prior)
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
        for score in (metrics, local_metrics):
            incomplete(score,clock_error or cap.get('error','sensor count mismatch'))
    log=(path/'launch.log').read_text(errors='replace')
    prepare=re.search(r'map preparation: ([.0-9]+) s',log)
    return dict(start_s=req['start_s'],motion_query=req['motion_query'],capture=cap,clock_error=clock_error,
        counts_match=observed==req['input_counts'],observed=observed,progress_frames=len(progress),
        valid_progress=sum(r['valid'] for r in progress),state_counts=dict(counts),state_changes=state_changes,
        tracking_windows=tracking_windows(progress,samples),tail=tail_report(progress),
        longest_valid_s=max((x['duration_s'] for x in tracking_windows(progress,samples)),default=0.),
        first_valid_s=(samples[0][0]-t0)/c.NS if samples else None,
        queries=queries,pose_messages=len(poses),metrics=metrics,local_metrics=local_metrics,last_reason=status[-1]['reason'],
        first_processed_s=(t0-int(truth.times[0]))/c.NS,
        map_preparation_s=float(prepare[1]) if prepare else None,status_reasons=dict(Counter(r['reason'] for r in status)))

def summarize(folder):
    truth=Reference(REFERENCE)
    mapping=folder/'outbound/mapping'
    prior_id=c.map_identity(mapping/'optimized_map.pcd','hawkins_vlp16_mei')
    prior=Outbound(mapping/'optimized_trajectory.tum',truth)
    plans=c.read_json(folder/'plans.json')
    results={}
    for name in plans:
        path=folder/'localization'/name
        if not (path/'capture.json').is_file(): continue
        results[name]=score_loc(path,truth,prior,prior_id)
    off=folder/'off/mapping/raw_trajectory.tum'
    ctrl=None
    if off.is_file():
        ctrl=aligned(*associated(off,truth))
        ctrl.update(identical_frontend=c.sha(off)==c.sha(folder/'full/mapping/raw_trajectory.tum'))
    metrics=folder/'full/loop_score/metrics.json'
    return dict(reference_length_m=float(np.linalg.norm(np.diff(truth.poses[:,:3,3],axis=0),axis=1).sum()),
        loop=c.read_json(metrics) if metrics.is_file() else None,off=ctrl,prior_identity=prior_id,outbound_map_fit=prior.alignment,
        prior_note='SE3 is fit using outbound map poses only. Reference body assumed coincident with IMU. Absolute localization errors include map distortion.',
        protocol='External rosbag play 1x, fresh ROS master and node for each start. Correct TRACKING+valid within 30 s then 5 s continuous, gap <=0.5 s. Any valid scored pose over 0.5 m or 5 deg fails. No pose fitting on return.',
        local_note='Secondary diagnostic only. For each scored return stamp q, choose outbound optimized trajectory stamp a by nearest reference XYZ (earliest tie). Compare inverse(G_a) @ G_q to inverse(M_a) @ P_q. G is reference, M is map trajectory, P is published pose. No distance filtering.',
        localization=results,missing=sorted(set(plans)-set(results)))

def main():
    summary=summarize(HERE)
    for name,r in summary['localization'].items():
        print(name,'global',r['metrics']['verdict'],'local',r['local_metrics']['verdict'],
              'counts_match',r['counts_match'],'queries',len(r['queries']),'poses',r['pose_messages'],r['state_counts'],r['last_reason'])
    print('outbound fit',summary['outbound_map_fit']['translation_m'])
    print('pending',summary['missing'])
    c.write_json(HERE/'results.json',summary)


def incomplete(score, reason):
    if not score['false_fixes']:
        score.update(verdict='INSUFFICIENT', reason=reason)


def tail_report(progress):
    """Integrate valid progress over the final five seconds of processed time."""
    origin, end = progress[0]['ns'], progress[-1]['ns']
    start = end-5*c.NS
    cursor = start
    largest = total = 0
    degraded = recovery = None
    for i, event in enumerate(progress):
        ns = event['ns']
        if event['state']=='DEGRADED' and degraded is None:
            degraded = (ns-origin)/c.NS
        if not (event['valid'] and event['state']=='TRACKING'):
            continue
        if degraded is not None and recovery is None:
            recovery = (ns-origin)/c.NS
        left = max(start, ns)
        right = min(ns+c.NS//2, progress[i+1]['ns'] if i+1<len(progress) else end)
        if right>left:
            largest = max(largest, left-cursor)
            total += right-left
            cursor = right
    return dict(valid_fraction=total/(5*c.NS), longest_gap_s=max(largest,end-cursor)/c.NS,
                first_degraded_s=degraded, first_recovery_s=recovery,
                last_state=progress[-1]['state'], last_valid=progress[-1]['valid'])


def map_details(prior, truth, expected):
    times = list(map(int,prior.stamps))
    reference, poses = prior.reference, prior.poses
    inv_ref, inv_est = np.linalg.inv(reference), np.linalg.inv(poses)
    def relative(i,j):
        return c.errors(inv_ref[i]@reference[j],inv_est[i]@poses[j])
    def errors(rows):
        return dict(translation_m=stats([p for p,r in rows]), rotation_deg=stats([r for p,r in rows]))
    rpe, sections = {}, {}
    for dt in (5,30):
        residuals = []
        for i, stamp in enumerate(prior.stamps):
            j = np.argmin(np.abs(prior.stamps-stamp-dt*c.NS))
            if abs(times[j]-stamp-dt*c.NS) <= c.NS//10:
                residuals.append(relative(i,j))
        rpe[str(dt)] = errors(residuals)
    for low,high in ((5,65),(65,95),(95,125)):
        idx = np.flatnonzero((prior.stamps >= truth.times[0]+low*c.NS) &
                             (prior.stamps <= truth.times[0]+high*c.NS))
        key = f'{low}-{high}'
        if len(idx)<2:
            sections[key] = None
            continue
        i,j=idx[0],idx[-1]
        def chord(ps):
            return float(np.linalg.norm(ps[i,:3,3]-ps[j,:3,3]))
        sections[key] = dict(errors([c.errors(reference[k],prior.transform@poses[k]) for k in idx]),
                             first_ns=times[i],last_ns=times[j],relative_m_deg=relative(i,j),
                             estimate_m=chord(poses),reference_m=chord(reference),
                             chord_error_m=chord(poses)-chord(reference))
    fit=prior.alignment
    return dict(times=times, fit=fit, rpe_s=rpe, sections_s=sections,
                missing=sorted(set(expected)-set(times)), extra=sorted(set(times)-set(expected)),
                exploratory_target=(fit['translation_m']['rmse']<=.2 and
                                    fit['translation_m']['p95']<=.30 and fit['rotation_deg']['p95']<=2.))


def compare_maps(data, expected):
    if set(data) != {'A','Btheta','B','C'}:
        raise ValueError('missing or unexpected paired maps')
    result = {}
    for a,b in [('A','Btheta'),('Btheta','B'),('B','C'),('A','C')]:
        def measure(d):
            t = d['fit']['translation_m']
            return dict(rmse_m=t['rmse'],p95_m=t['p95'],p95_deg=d['fit']['rotation_deg']['p95'])
        x,y = measure(data[a]),measure(data[b])
        gain = {k:x[k]-y[k] for k in x}
        same = data[a]['times']==data[b]['times']==list(expected)
        result[a+'->'+b] = dict(gain=gain, complete=same,
            common_samples=len(set(data[a]['times']) & set(data[b]['times'])),
            improved=same and gain['rmse_m']>0 and gain['p95_m']>0 and gain['p95_deg']>=0)
    return result


if __name__=='__main__':main()
