"""Score frozen Easy and Medium accuracy experiments without feeding GT to a matcher."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
import subprocess

import numpy as np
import yaml
from scipy.spatial.transform import Rotation,Slerp

import accuracy_ncd as a
import evaluate_ncd as baseline
import motion_ncd_study as motion
import ncd_common as c
import ncd_easy as easy
import ncd_medium
import research_ncd as old


def checked(root,r,name):
    return old.verified_file(root,r['files'],name)


def sensor_capture(out, case):
    folder,r=motion.select_capture(out,case)
    if r['protocol']!=c.sha(out/'protocol.json') or r['identity']!=a.identity(case):
        raise ValueError('invalid capture binding: '+case)
    for name in ('raw_trajectory.tum','state.csv','camera.csv','events.csv','launch.yaml'):
        checked(folder,r,name)
    return folder,r


def gravity_input(manifest):
    import rosbag
    bag_path=manifest['sequences']['easy']['bag']
    times=[];values=[]
    with rosbag.Bag(bag_path) as bag:
        for _,msg,_ in bag.read_messages(topics=[manifest['profile']['imu']]):
            acc,g=msg.linear_acceleration,msg.angular_velocity
            times.append(msg.header.stamp.to_nsec());values.append((g.x,g.y,g.z,acc.x,acc.y,acc.z))
    return np.array(times,dtype=np.int64),np.array(values)


def gravity_samples(truth,times,imu,split):
    windows=[]
    for i in range(len(times)):
        j=np.searchsorted(times,times[i]+c.NS,side='left')
        w=a.stationary_prefix(times[i:j+1],imu[i:j+1])
        if w['eligible']:windows.append([int(times[i]),int(times[min(j,len(times)-1)])])
    t0=truth.times[0]
    valid=(times>=t0)&(times<=truth.times[-1])
    t=times[valid]
    ref_s=(truth.times-t0)*1e-9
    s=(t-t0)*1e-9
    evals=Slerp(ref_s,Rotation.from_matrix(truth.poses[:,:3,:3]))(s)
    values=evals.apply(imu[valid,3:])
    out={}
    for key,sel in [('all',np.ones(len(s),bool)),('first',t<split),('second',t>=split)]:
        # Integrate only supported intervals: extrapolation, missing IMU and GT gaps are excluded.
        after=np.searchsorted(truth.times,t,side='left').clip(1,len(truth.times)-1)
        ok=(truth.times[after]-truth.times[after-1])<=c.MAX_GAP
        dt=np.diff(s)
        pairs=sel[:-1]&sel[1:]&ok[:-1]&ok[1:]&(dt<=.05)
        if not np.any(pairs):
            out[key]={'reason':'no reference coverage'};continue
        proxy=-np.average((values[:-1]+values[1:])[pairs]/2,axis=0,weights=dt[pairs])
        out[key]=dict(samples=int(sum(sel&ok)),proxy=proxy.tolist())
    return dict(start_ns=int(times[0]),prefix=a.stationary_prefix(times[:202],imu[:202]),
                init_last_ns=int(times[29]),init_mean=imu[:30].mean(axis=0).tolist(),
                gt_covers_init=bool(truth.at(times[0]) is not None and truth.at(times[29]) is not None),
                stationary_windows=windows,reference=out)


def gravity_case(path,transform,grav):
    with path.open() as f: rows=list(csv.DictReader(f))
    if not rows:return {'reason':'no estimator state'}
    report={}
    for name,row in [('initial_output',rows[0]),('final_output',rows[-1])]:
        state={k:float(v) for k,v in row.items()}; vec=np.array([state['g'+i] for i in 'xyz'])
        world=np.array(transform)[:3,:3]@vec
        compare={}
        for k,w in grav['reference'].items():
            if 'proxy' in w:
                proxy=np.array(w['proxy'])
                compare[k]=float(np.degrees(np.arccos(np.clip(world@proxy/(np.linalg.norm(world)*np.linalg.norm(proxy)),-1,1))))
        report[name]=dict(state=state,world_gravity=world.tolist(),angle_deg=compare)
    return report


def verified_visual(normal,zero):
    left=(normal/'events.csv').read_text().splitlines()[1:]
    right=(zero/'events.csv').read_text().splitlines()[1:]
    with (zero/'state.csv').open() as f: zero_rows=list(csv.DictReader(f))
    with (normal/'state.csv').open() as f: regular=list(csv.DictReader(f))
    keys=('visual_matrix','visual_vector','q')
    same=a.same_events(left,right)
    all_zero=bool(zero_rows) and all(float(r[k])==0 for r in zero_rows for k in keys)
    contribution=any(float(r['q'])*float(r['visual_matrix'])>0 for r in regular)
    return dict(comparable=same and all_zero and contribution, matched_events=same,events=len(left),
                zero=all_zero,original_contributes=contribution, original_updates=len(regular),zero_updates=len(zero_rows))


def graph_references(snapshot,truth):
    with snapshot.open() as f:
        n,m=map(int,next(f).split())
        poses=[truth.at(c.ns(next(f).split()[0])) for _ in range(n)]
        result={}
        for _ in range(m):
            row=next(f).split()
            first,second,loop=map(int,row[:3])
            if loop and poses[first] is not None and poses[second] is not None:
                result[first,second]=np.linalg.inv(poses[first])@poses[second]
    return result


def graphs(folder,receipt,truth,grid,split,dest):
    snapshot=checked(folder,receipt,'graph_snapshot.txt')
    checked(folder,receipt,'raw_trajectory.tum')
    ref=graph_references(snapshot,truth)
    refs=dest/(folder.name+'-reference.txt')
    with refs.open('x') as f:
        for (i,j),p in ref.items():
            v=np.r_[p[:3,3],Rotation.from_matrix(p[:3,:3]).as_quat()]
            f.write('%d %d '%(i,j)+' '.join('%.17g'%x for x in v)+'\n')
    result=dest/(folder.name+'-graph')
    subprocess.run([str(a.BIN/'ncd_graph_study'),str(folder),str(refs),str(result)],check=True)
    tracks={p.stem:c.read_tum(p) for p in sorted(result.glob('*.tum'))}
    report=a.compare_tracks(tracks,truth,grid,split)
    return dict(results=report, actual_edges=old.edge_ids(folder), reference_edges=[list(k) for k in ref],
        snapshot=c.sha(snapshot),solver=c.sha(a.BIN/'ncd_graph_study'),
        applied={p.name:c.sha(p) for p in sorted(result.glob('*.edges'))},kind='diagnostic only')


def local_anchor_pair(folder,truth,reference,stamp,candidate,split):
    medium=reference.at(stamp)
    if medium is None:return {'reason':'reference absent'}
    raw=c.read_tum(folder/'raw_trajectory.tum');mapped=c.read_tum(folder/'optimized_trajectory.tum')
    rows=[]
    for ident,t in old.read_nodes(folder,raw):
        gt=truth.at(t);est=mapped.at(t)
        if gt is None or est is None:continue
        d=float(np.linalg.norm(gt[:3,3]-medium[:3,3]))
        if d<=8.:
            prediction=est@np.linalg.inv(gt)@medium
            rows.append((d,ident,int(t>=split),int(t),c.errors(prediction,candidate)))
    result={}
    for lap in (0,1):
        group=[r for r in rows if r[2]==lap]
        if group:
            d,i,_,t,e=min(group)
            predicted=mapped.at(t)@np.linalg.inv(truth.at(t))@medium
            result[str(lap+1)]=dict(distance_m=d,id=i,stamp_ns=t,predicted=predicted.tolist(),error=list(e))
        else:result[str(lap+1)]={'reason':'no local anchor within 8 m'}
    return result


def static_cohorts(original,extra=None):
    result={'original':original,'supplement':None}
    if extra is not None:
        result['supplement']=ncd_medium.aggregate(extra['eligible'],extra['attempts'])
    return result


def truth_for(m,seq):
    path=Path(m['sequences'][seq]['gt'])
    if c.sha(path)!=m['files'][str(path)]:
        raise ValueError('changed ground truth: '+seq)
    return c.read_gt(path,np.asarray(m['T_base_imu']))


def paired_report(tracks,truth,grid,split):
    comparison=a.compare_tracks(tracks,truth,grid,split)
    coverage={k:easy.coverage(t,truth,split) for k,t in tracks.items()}
    times=np.asarray(comparison['common_ns'],dtype=np.int64)
    common=c.Trajectory(times,np.repeat(np.eye(4)[None,:,:],len(times),axis=0)) if len(times)>=2 else None
    coverage['common']=easy.coverage(common,truth,split) if common is not None else {'ok':False}
    comparison['coverage']=coverage
    comparison['usable']=bool(comparison['variants']) and all(row['ok'] for row in coverage.values())
    return comparison


def stationary_report(out,m,gravity,truth,grid):
    try:
        folder=batch_folder(out,'stationary-set','stationary.json')
    except ValueError:
        if gravity['stationary_windows']:return {'verdict':'INSUFFICIENT','reason':'missing matched-start captures'}
        return {'verdict':'INSUFFICIENT','reason':'no continuous stationary IMU window'}
    record=c.read_json(folder/'stationary.json')
    if record['protocol']!=c.sha(out/'protocol.json') or record['source_sha256']!=m['files'][m['sequences']['easy']['bag']]:
        raise ValueError('stationary set has different input')
    if not gravity['stationary_windows']:
        if record['start_ns'] is not None:raise ValueError('stationary start lacks sensor support')
        return {'verdict':'INSUFFICIENT','reason':record['reason'],'set':folder.name}
    if (record['start_ns']!=gravity['stationary_windows'][0][0]
            or record['bag_sha256']!=c.sha(folder/'easy-common-start.bag')):
        raise ValueError('mismatched stationary window')
    tracks={}
    for case in ('base','shift','stationary'):
        name,digest=record['captures'][case]
        path=folder/name
        cap=c.read_json(old.verified_file(path,{'replay.json':digest},'replay.json'))
        if (not cap['complete'] or cap['case']!=case or cap['bag_sha256']!=record['bag_sha256']
                or cap['identity']!=a.identity(case) or cap['protocol']!=record['protocol']):
            raise ValueError('inconsistent synchronized stationary capture')
        tracks[case]=c.read_tum(checked(path,cap,'raw_trajectory.tum'))
    data=paired_report(tracks,truth,grid,m['split_ns'])
    supported=truth.at(record['start_ns']) is not None
    score=None
    if data['usable']:
        v=data['variants']
        score=v['stationary']['holdout']['abs_z_p95']<v['shift']['holdout']['abs_z_p95']
    return dict(verdict=status(score),start_ns=record['start_ns'],reference_at_start=supported,paired=data,set=folder.name)


def easy_report(out,dest,m):
    truth=truth_for(m,'easy')
    split=m['split_ns']
    cases=['base','shift','no_visual','lio']
    captures={k:sensor_capture(out,k) for k in cases}
    tracks={k:c.read_tum(p/'raw_trajectory.tum') for k,(p,_) in captures.items()}
    grid=tracks['base'].times
    paired=paired_report({k:tracks[k] for k in ('base','shift')},truth,grid,split)
    comparisons={k:paired_report({'shift':tracks['shift'],k:tracks[k]},truth,grid,split) for k in ('no_visual','lio')}
    gravity=gravity_samples(truth,*gravity_input(m),split)
    detail={}
    for k,(path,receipt) in captures.items():
        coverage=easy.coverage(tracks[k],truth,split)
        fit=comparisons.get(k,paired)['variants'].get(k,{})
        report=(gravity_case(path/'state.csv',fit['T_world_map'],gravity) if fit
                else {'reason':'no common alignment for gravity'})
        detail[k]=dict(coverage=coverage,gravity=report,
                       camera=receipt.get('camera'))
        quality=path/'livo_quality.csv'
        if quality.is_file():
            checked(path,receipt,'livo_quality.csv')
            with quality.open() as f: rows=list(csv.DictReader(f))
            valid=[float(r['visual_rms']) for r in rows if float(r['visual_valid'])>0 and np.isfinite(float(r['visual_rms']))]
            detail[k]['visual']=dict(frames_with_obs=len(valid),observations=sum(int(r['visual_valid']) for r in rows),rms_p95=float(np.percentile(valid,95)) if valid else None)
    graphs_result={};maps={}
    for k in ('original_graph','shift_graph','weighted'):
        path,receipt=sensor_capture(out,k)
        motion.require_sensor_map(path,receipt)
        opt=c.read_tum(checked(path,receipt,'optimized_trajectory.tum'))
        fit=c.align_easy(opt,truth,split)
        coverage=easy.coverage(opt,truth,split)
        if not coverage['ok']: fit.update(usable=False,reason='trajectory coverage failed')
        fit['map_identity']=receipt['map']
        fit['map_receipt']=c.sha(path/'replay.json')
        c.write_json(dest/(k+'-alignment.json'),fit)
        for name in receipt['files']:
            if name.startswith('submaps/') or name in ('graph_edges.csv','backend_summary.json','submaps.csv'):
                checked(path,receipt,name)
        labels=easy.freeze_labels(path,truth,split)
        loops=easy.score_graph(path,labels,coverage['ok'])
        maps[k]=dict(map=receipt['map'],usable=fit['usable'],holdout=fit.get('holdout_p95'),coverage=coverage,
                     p95_fit=fit.get('fit_p95'),loop={f:loops[f] for f in ('verdict','recall','precision','wrong_edges','Q','H','P','U','lower_bound')})
        if k!='weighted':graphs_result[k]=graphs(path,receipt,truth,grid,split,dest)
    gravity['stationary_comparison']=stationary_report(out,m,gravity,truth,grid)
    diffs={}
    for left,right,allowed in [('base','shift',('localization/calibration_id','time_offset/img_time_offset')),
                               ('shift','no_visual',('evaluation/zero_visual',)),
                               ('shift','lio',('common/img_en',))]:
        diffs[left+'_to_'+right]=a.compare_parameters(captures[left][1]['params'],captures[right][1]['params'],
                                                      ('evaluation/output_dir',*allowed))
    graph_libraries={k:sensor_capture(out,k)[1]['software'][str(a.ROOT/'devel/lib/liblaser_mapping.so')]
                     for k in ('shift_graph','weighted')}
    return dict(mapper_libraries=graph_libraries,parameter_differences=diffs,paired=paired,controls_paired=comparisons,details=detail,gravity=gravity,graphs=graphs_result,maps=maps,
                visual=verified_visual(captures['shift'][0],captures['no_visual'][0]))


def batch_folder(root, label, marker):
    choices=[p.parent for p in sorted(root.glob(label+'-*/'+marker))
             if marker=='control.json' or c.read_json(p).get('complete')]
    selected=motion.selected_attempts.get().get(label)
    if selected:choices=[p for p in choices if p.name==selected]
    if len(choices)!=1:
        raise ValueError('expected one sealed '+label+' batch, found '+str(choices))
    return choices[0]


def verified_batch(out, label, protocol, candidate, receipt):
    folder=receipt.parent
    seal=c.read_json(receipt)
    bindings=seal['bindings']
    if not seal['complete'] or seal['label']!=label or bindings['protocol']!=c.sha(out/'protocol.json'):
        raise ValueError('unbound matching batch '+label)
    for name,key in [('queries.json','plan'),('results.yaml','results')]:
        old.verified_file(folder,{name:seal[key]},name)
    plan=c.read_json(folder/'queries.json')
    results=yaml.safe_load((folder/'results.yaml').read_text())
    m=baseline.load_manifest(Path(protocol['run']))
    if candidate:
        map_dir,mapping=sensor_capture(out,'weighted')
        med,cap=sensor_capture(out,'medium')
        a.check_pair(mapping['identity'],cap['identity'])
        a.compare_parameters(mapping['params'],cap['params'],('evaluation/output_dir','common/direct_bag_path',
                                                               'evaluation/loop_weight'))
        prior=motion.require_sensor_map(map_dir,mapping)
    else:
        map_dir=Path(protocol['run'])/'on'
        med=Path(protocol['study'])/'medium'
        prior,_=baseline.frozen_map(map_dir.parent,m)
    if (Path(bindings['map_source'])!=map_dir or Path(bindings['medium_source'])!=med
            or Path(plan['map'])!=prior or c.sha(prior)!=bindings['map']
            or c.sha(str(prior)+'.yaml')!=bindings['metadata'] or bindings['replay']!=c.sha(med/'replay.json')):
        raise ValueError('mixed search, map or Medium capture')
    for path,d in bindings['medium_clouds'].items():
        if Path(path).parent!=med/'submaps' or c.sha(path)!=d:
            raise ValueError('unbound query cloud')
    roster=([155] if label.endswith('recheck') else list(old.OFFSETS)+[protocol['rules']['real_control_offset_s']])
    if roster!=[q['offset_s'] for q in plan['queries']] or roster!=[r['offset_s'] for r in results]:
        raise ValueError('wrong score roster')
    for q in plan['queries']:
        if 'reason' not in q:
            for path in [q['cloud']]+[v['cloud'] for v in q['verification']]:
                if path not in bindings['medium_clouds']:raise ValueError('unsealed plan cloud')
    return map_dir,plan,results


def search_area(row, fit, reference):
    if reference is None or not fit.get('transform'):
        return {'reason':'no map-to-survey diagnostic'}
    xyz=(np.linalg.inv(np.array(fit['transform']))@reference)[:3,3]
    visit=[]
    stages=row.get('stages',[])
    for job in row.get('work',[]):
        if job['depth']!=0 or not(np.all(xyz[:2]>=np.array(job['low'])[:2]) and
                                  np.all(xyz[:2]<=np.array(job['high'])[:2])):continue
        reached=[s for s in stages if s['job']==job['job']]
        visit.append(dict(tile=job['tile'],levels=job['levels'],first=reached[0] if reached else None,
                          last=reached[-1] if reached else None))
    return dict(frame='diagnostic map XY bounding box',xyz=xyz.tolist(),tiles=visit,
                reason=None if visit else 'outside all initial tile bounding boxes')


def motion_report(out,protocol,m,dest):
    run=Path(protocol['run'])
    easy_truth,medium_truth=(truth_for(m,k) for k in ('easy','medium'))
    result={}
    for label in ('original-recheck','original-original','original-round_robin','original-slow','candidate-round_robin'):
        receipt=batch_folder(out,label,'receipt.json')/'receipt.json'
        candidate=label.startswith('candidate')
        map_dir,plan,results=verified_batch(out,label,protocol,candidate,receipt)
        if candidate:
            fit=c.read_json(dest/'weighted-alignment.json')
            _,mapping=sensor_capture(out,'weighted')
            if fit.get('map_identity')!=mapping['map'] or fit.get('map_receipt')!=c.sha(map_dir/'replay.json'):
                raise ValueError('wrong alignment for candidate')
        else:
            fit=old.archived_alignment(run,c.read_json(Path(protocol['study'])/'match-bound.json')['reference'])
        rows=[]
        for q,r in zip(plan['queries'],results):
            stamp=q.get('stamps_ns',[None])[0]
            ref=medium_truth.at(stamp) if stamp else None
            checks=q.get('verification',[])
            expected=[v['id'] for v in checks]
            hyps=[]
            for h in r.get('hypotheses',[]):
                actual=h.get('verification',[])
                if expected!=[v['id'] for v in actual]:raise ValueError('verification roster changed')
                survives=len(actual)==3 and all(v['consistent'] for v in actual)
                if survives!=h['survives']:raise ValueError('verification result mismatch')
                pose=np.array(h['pose'])
                grade=old.grade_pose(survives,pose,ref,fit)
                local=local_anchor_pair(map_dir,easy_truth,medium_truth,stamp,pose,m['split_ns'])
                hyps.append(dict(diagnostic_error=grade['diagnostic_error'],local=local,survives=survives,overlap=h['overlap'],
                                 rmse_m=h.get('rmse_m'),verification=[{k:v for k,v in x.items() if k!='pose'} for x in actual]))
            winner=r.get('selected_pose')
            if not label.endswith('recheck') and 'reason' not in q:
                decision=('insufficient' if len(checks)!=3 else motion.decision(r['complete'],[h['survives'] for h in hyps]))
                if decision!=r['decision'] or (winner is not None)!=(decision=='unique'):
                    raise ValueError('worker decision disagrees with independent scoring')
                if winner is not None:
                    only=next(h['pose'] for h in r['hypotheses'] if h['survives'])
                    if not np.array_equal(winner,only):raise ValueError('wrong winning hypothesis')
            grade=old.grade_pose(winner is not None,np.array(winner) if winner is not None else None,ref,fit)
            if r['decision']=='insufficient':
                grade.update(accuracy='UNSCORABLE',reason=r.get('reason','missing independent verification observations'))
            wait=max((v.get('wait_seconds',0) for v in checks),default=0)
            elapsed=r.get('search_seconds',0)
            compute=r.get('total_compute_seconds',elapsed)
            row=dict(offset_s=q['offset_s'],anchor_ns=stamp,ids=q.get('ids'),far_id=q.get('far_id'),
                     decision=r['decision'],reason=r.get('reason',r.get('search_reason')),complete=r.get('complete',False),
                     accuracy=grade,search_seconds=elapsed,compute_seconds=compute,observation_wait_seconds=wait,
                     earliest_decision_s=max(wait,elapsed)+(compute-elapsed),
                     over_budget_s=max(0,elapsed-r.get('budget_seconds',elapsed)),hypotheses=hyps,
                     diagnostic_area=search_area(r,fit,ref),
                     first_reference_consistent_candidate=None,
                     levels=dict(Counter(level for w in r.get('work',[]) for level in w['levels'])),
                     last_stage=(r.get('stages') or [None])[-1])
            for stage in r.get('stages',[]):
                if stage['stage'].startswith(('new candidate:', 'duplicate:')):
                    idx=int(stage['stage'].partition(':')[2])
                    err=hyps[idx]['diagnostic_error']
                    if err and err[0]<=.5 and err[1]<=5.:
                        row['first_reference_consistent_candidate']=stage
                        break
            if row['first_reference_consistent_candidate'] is None:
                row['candidate_stage_reason']='no traceable candidate within diagnostic tolerance'
            rows.append(row)
        official=[r for r in rows if r['offset_s'] in old.OFFSETS]
        certified=[r['accuracy']['accuracy'] for r in official]
        result[label]=dict(receipt=str(receipt.relative_to(out)),receipt_sha256=c.sha(receipt),queries=official,
                real_control=next((r for r in rows if r['offset_s'] not in old.OFFSETS),None),
                decisions=dict(Counter(r['decision'] for r in official)),planned=len(official),
                complete=sum(r['complete'] for r in official),unique=sum(r['decision']=='unique' for r in official),
                certified_correct=certified.count('CORRECT'),unscorable=certified.count('UNSCORABLE'),
                certified_rate=None if 'UNSCORABLE' in certified or label.endswith('recheck') else certified.count('CORRECT')/len(official))
    return result


def status(value):
    return 'INSUFFICIENT' if value is None else ('PASS' if value else 'FAIL')


def conclusions(easy_results, searches, synthetic, static):
    variants=easy_results['paired']['variants']
    graphs=easy_results['graphs']
    outcomes={}
    for case,graph in graphs.items():
        g=graph['results']['variants']
        edges=graph['actual_edges']
        interventions={}
        for first,last in edges:
            prefix='edge_%d_%d_'%(first,last)
            h0=g['none']['holdout']
            values={}
            for suffix in ('original','quarter','reference'):
                if prefix+suffix not in g:continue
                h=g[prefix+suffix]['holdout']
                values[suffix]={k:h[k]-h0[k] for k in ('xy_p95','abs_z_p95','xyz_p95','rotation_p95')}
            interventions[prefix]=values
        def improves(k):
            return any(delta['original'][k]>0 for delta in interventions.values()) and all(
                delta['quarter'][k]<delta['original'][k] for delta in interventions.values() if delta['original'][k]>0)
        ok=(improves('xy_p95') and improves('abs_z_p95') and all(
            g['all_quarter']['holdout'][k]<=g['all_original']['holdout'][k] for k in ('xyz_p95','rotation_p95')))
        outcomes[case]=dict(verdict=status(ok if edges else None),deltas=interventions)
    b=searches['original-original'];r=searches['original-round_robin']
    real=searches['candidate-round_robin']['real_control']
    real_grade=real['accuracy']['accuracy']
    candidate=easy_results['maps']['weighted']
    old155=searches['original-recheck']['queries'][0]
    height=(variants['shift']['holdout']['abs_z_p95']<variants['base']['holdout']['abs_z_p95']
            if easy_results['paired']['usable'] else None)
    return dict(height_time_shift=status(height),
                gravity_init=easy_results['gravity']['stationary_comparison']['verdict'],
                visual_comparable=status(easy_results['visual']['comparable']),edge_weight=outcomes,
                candidate_map_alignment=status(candidate['usable']),
                ruled_out_archived_155=status({'old_candidate_rejected':True,'old_candidate_survives':False}.get(old155['decision'])),
                synthetic_controls=synthetic['control']['synthetic'],
                real_positive=status(None if real_grade=='UNSCORABLE' else real_grade=='CORRECT'),
                within_budget_improvement=status(any(f['decision']=='incomplete' and t['complete']
                    and f['offset_s'] in (20,65,110) and bool(t['hypotheses'])
                    and t['decision'] in ('unique','ambiguous','rejected') and t['over_budget_s']==0
                    for f,t in zip(b['queries'],r['queries']))),
                static_original=static['original']['verdict'],
                static_supplement=static['supplement']['verdict'] if static['supplement'] else 'INSUFFICIENT')


def read_static(protocol, supplement, dest):
    run=Path(protocol['run']);m=baseline.load_manifest(run)
    baseline_score=run/'rescored/final/summary.json'
    window_score=Path(protocol['study'])/'research_summary.json'
    for file in (baseline_score,window_score):
        if c.sha(file)!=protocol['dependencies'].get(str(file)):
            raise ValueError('static cohort input differs from frozen protocol: '+str(file))
    orig=c.read_json(baseline_score)['localization']
    historical=c.read_json(window_score)
    orig=dict(orig,windows=historical['stationary']['covered'])
    if orig['eligible']!=len(m['starts']):raise ValueError('original static roster mismatch')
    out=static_cohorts(orig)
    if supplement:
        extra=baseline.load_manifest(supplement)
        if extra['files'][extra['sequences']['medium']['bag']]==m['files'][m['sequences']['medium']['bag']]:
            raise ValueError('supplement duplicates original Medium bag')
        problems=baseline.input_problems(extra)
        if any(problems.values()) or extra['profile']!=m['profile']:
            raise ValueError('invalid supplement identity')
        if extra['start_selection']!=m['start_selection'] or extra['thresholds']!=m['thresholds']:
            raise ValueError('supplement stationary selection protocol differs')
        recalculated=baseline.select_starts(extra['sequences']['medium']['bag'],extra['profile'],
            c.read_gt(extra['sequences']['medium']['gt'],np.eye(4)),c.read_gt(extra['sequences']['easy']['gt'],np.eye(4)),
            extra['start_selection']['settings'])
        if recalculated!=extra['starts']:
            raise ValueError('supplement independent segments differ from the recorded roster')
        if baseline.frozen_map(supplement,extra)[1]!=baseline.frozen_map(run,m)[1]:
            raise ValueError('supplement static map differs')
        target=dest/'supplement'
        target.mkdir()
        baseline.score(supplement,extra,problems,target)
        out['supplement']=c.read_json(target/'localization.json')
    return out


def evidence_index(out,plan,supplement):
    attempts={}
    files={}
    for k in plan['cases']:
        if k=='stationary':continue
        path,cap=sensor_capture(out,k)
        attempts[k]=path.name
        files[str(path/'replay.json')]=c.sha(path/'replay.json')
    for k in ('original-recheck','original-original','original-round_robin','original-slow','candidate-round_robin','heldout-controls'):
        marker='control.json' if k=='heldout-controls' else 'receipt.json'
        path=batch_folder(out,k,marker)
        attempts[k]=path.name
        files[str(path/marker)]=c.sha(path/marker)
        if k=='heldout-controls':
            for receipt in sorted(path.glob('*/receipt.json')):
                files[str(receipt)]=c.sha(receipt)
    if list(out.glob('stationary-set-*/stationary.json')):
        path=batch_folder(out,'stationary-set','stationary.json')
        attempts['stationary-set']=path.name
        files[str(path/'stationary.json')]=c.sha(path/'stationary.json')
    for path in [Path(plan['run'])/'on'/name for name in ('raw_trajectory.tum','optimized_trajectory.tum','submaps.csv')]:
        files[str(path)]=c.sha(path)
    if supplement:
        for path in sorted(supplement.rglob('*')):
            if path.is_file() and ('medium' in path.relative_to(supplement).parts or path.name=='manifest.json'):
                files[str(path)]=c.sha(path)
    return dict(protocol=c.sha(out/'protocol.json'),attempts=attempts,files=files,
                graph_solver=c.sha(a.BIN/'ncd_graph_study'))


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output',type=Path,required=True)
    cli.add_argument('--dest',type=Path,required=True)
    cli.add_argument('--static-run',type=Path)
    cli.add_argument('--evidence',type=Path,help='reuse the precise input receipts selected by a previous score')
    args=cli.parse_args()
    out=args.output.resolve()
    dest=args.dest.resolve()
    plan=a.read_protocol(out)
    for path,d in plan['dependencies'].items():
        if c.sha(path)!=d:raise ValueError('changed frozen evidence: '+path)
    m=baseline.load_manifest(Path(plan['run']))
    if any(baseline.input_problems(m).values()):raise ValueError('frozen inputs have changed')
    c.new_dir(dest)
    if args.evidence:
        previous=c.read_json(args.evidence)
        if previous['protocol']!=c.sha(out/'protocol.json'):
            raise ValueError('wrong evidence protocol')
        motion.selected_attempts.set(previous['attempts'])
    index=evidence_index(out,plan,args.static_run)
    if args.evidence and index!=previous:
        raise ValueError('sealed scoring inputs have changed')
    c.write_json(dest/'evidence.json',index)
    easy_results=easy_report(out,dest,m)
    searches=motion_report(out,plan,m,dest)
    control=batch_folder(out,'heldout-controls','control.json')
    synthetic=read_controls(control)
    static=read_static(plan,args.static_run,dest)
    report=dict(protocol_sha256=c.sha(out/'protocol.json'),evidence_sha256=c.sha(dest/'evidence.json'),historical_sha256=plan['dependencies'],
                captures={k:c.sha(sensor_capture(out,k)[0]/'replay.json') for k in plan['cases'] if k!='stationary'},
                controls=synthetic,static=static,easy=easy_results,motion=searches,
                verdicts=conclusions(easy_results,searches,synthetic,static))
    c.write_json(dest/'report.json',report)
    print(json.dumps(report['verdicts'],ensure_ascii=False))


def read_controls(folder):
    recorded=c.read_json(folder/'control.json')
    reference=np.array(c.read_json(folder/'fixtures/labels.json')['T_map_query'])
    actual={}
    for name in ('btc_observable','rich_repeated_rooms'):
        path=folder/recorded[name]['folder']
        seal=c.read_json(path/'receipt.json')
        for f,k in [('queries.json','plan'),('results.yaml','results')]:
            old.verified_file(path,{f:seal[k]},f)
        bound=seal['bindings']
        plan=c.read_json(path/'queries.json')
        if (bound['labels']!=c.sha(folder/'fixtures/labels.json') or bound['map']!=c.sha(plan['map'])
                or bound['metadata']!=c.sha(str(plan['map'])+'.yaml') or any(c.sha(p)!=h for p,h in bound['clouds'].items())):
            raise ValueError('synthetic control inputs have changed')
        row=yaml.safe_load((path/'results.yaml').read_text())[0]
        err=list(c.errors(reference,np.array(row['selected_pose']))) if row['decision']=='unique' else None
        if row['decision']!=recorded[name]['decision'] or err!=recorded[name]['error']:
            raise ValueError('inconsistent synthetic score')
        actual[name]=dict(decision=row['decision'],error=err)
    pos=actual['btc_observable']['error']
    neg=actual['rich_repeated_rooms']['decision']
    actual['control']=motion.controls(pos is not None and pos[0]<=.5 and pos[1]<=5,neg=='unique',neg=='ambiguous')
    return actual


if __name__=='__main__':main()
