#!/usr/bin/python3
"""Offline NCD motion queries and Easy pose-graph diagnostics."""
import argparse
import csv
import fcntl
from pathlib import Path
import subprocess
import sys

import numpy as np
import scipy
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

import evaluate_ncd as baseline
import ncd_common as c

OFFSETS = (20, 65, 110, 155)
BIN = baseline.ROOT / 'devel/lib/sa_livo'
PACKAGE = baseline.ROOT / 'src/sa_livo'


def bind(run, output, stage):
    if run == output or run in output.parents or output in run.parents:
        raise ValueError('use a research directory separate from the baseline run')
    manifest = baseline.load_manifest(run)
    if manifest['profile']['camera'] != 'cam0':
        raise ValueError('research protocol requires physical cam0')
    truth_files={sequence['gt'] for sequence in manifest['sequences'].values()}
    for path,digest in manifest['files'].items():
        if stage=='score' or path in truth_files:
            continue
        if c.sha(path)!=digest:
            raise ValueError('frozen input changed: '+path)
    prior=run/'on/optimized_map.pcd'
    if stage=='score':
        # Each scoring section checks its own dependencies and can survive gaps in another.
        protocol=c.read_json(output/'protocol.json')
        if protocol['baseline']!=str(run) or protocol['manifest']!=c.sha(run/'manifest.json'):
            raise ValueError('baseline identity differs from research protocol')
        return manifest,prior
    prior, identity = baseline.frozen_map(run, manifest)
    protocol = dict(baseline=str(run), manifest=c.sha(run/'manifest.json'), map=identity,
                    offsets_s=list(OFFSETS), calibration=manifest['profile']['id'], version=1)
    if stage=='collect' and not output.exists():
        c.new_dir(output)
        c.write_json(output/'protocol.json', protocol)
    if c.read_json(output/'protocol.json') != protocol:
        raise ValueError('research input identity changed')
    return manifest, prior


def capture_files(folder):
    paths = [folder/name for name in ('raw_trajectory.tum','optimized_trajectory.tum','submaps.csv',
                                      'graph_edges.csv','backend_summary.json')]
    paths.extend(sorted((folder/'ablation').glob('*.tum')))
    paths.extend(sorted((folder/'submaps').glob('*.pcd')))
    return {str(p.relative_to(folder)): c.sha(p) for p in paths}


def collect(output, manifest, kind):
    folder = output/kind
    c.new_dir(folder)
    cmd = ['roslaunch','sa_livo','ncd_research.launch','bag:='+manifest['sequences'][kind]['bag'],
           'output:='+str(folder),'ablation:='+str(kind=='easy').lower()]
    expected = manifest['effective']['on']
    switches = {'/laserMapping/common/direct_bag_path','/laserMapping/evaluation/output_dir',
                '/laserMapping/evaluation/research_ablation'}
    params = baseline.verified_params(cmd,expected,switches)
    if (params['/laserMapping/common/direct_bag_path'] != manifest['sequences'][kind]['bag'] or
            params['/laserMapping/evaluation/output_dir'] != str(folder) or
            params['/laserMapping/evaluation/research_ablation'] != (kind=='easy')):
        raise ValueError('unexpected research launch parameters')
    record = dict(complete=False,command=cmd,params=params,
                  software={str(p):c.sha(p) for p in (BIN/'fastlivo_mapping',
                      baseline.ROOT/'devel/lib/libloop_closure.so', PACKAGE/'launch/ncd_research.launch')})
    c.write_json(folder/'replay.json',record)
    with (folder/'launch.log').open('w') as log:
        proc=subprocess.run(cmd,env=baseline.sensor_env(),stdout=log,stderr=subprocess.STDOUT)
    log=(folder/'launch.log').read_text(errors='replace')
    if proc.returncode or '[ DIRECT BAG ] finished:' not in log or 'process has finished cleanly' not in log:
        raise ValueError('incomplete mapper replay: '+str(folder/'launch.log'))
    summary=c.read_json(folder/'backend_summary.json')
    if not summary['finished'] or summary['skipped_frames'] or summary['submaps']<3:
        raise ValueError('incomplete research submaps')
    if kind=='easy' and not (folder/'ablation/all.tum').is_file():
        raise ValueError('rebuild fastlivo_mapping for offline ablation')
    record.update(complete=True,files=capture_files(folder))
    c.write_json(folder/'replay.json',record)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    stages=parser.add_subparsers(dest='stage',required=True)
    collect_parser=stages.add_parser('collect')
    collect_parser.add_argument('--sequence',choices=('easy','medium'),required=True)
    scoring=stages.add_parser('score')
    scoring.add_argument('--revision',help='write updated scoring under scores/NAME')
    matching=stages.add_parser('match')
    for sub in (matching,scoring):
        sub.add_argument('--batch',default='default',help='name for a separately frozen set of search attempts')
    for sub in (collect_parser,matching,scoring):
        sub.add_argument('--run',type=Path,required=True)
        sub.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    run,output=args.run.resolve(),args.output.resolve()
    manifest,prior=bind(run,output,args.stage)
    with (output/'.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.stage=='collect':
            collect(output,manifest,args.sequence)
        else:
            if not args.batch or not all(ch.isalnum() or ch in '-_' for ch in args.batch):
                raise ValueError('invalid batch name')
            receipt=output/('match.json' if args.batch=='default' else 'match-'+args.batch+'.json')
            if args.stage=='match':
                match(output,manifest,prior,run,receipt)
                return
            dest=output
            if args.revision:
                if args.revision in ('.','..') or Path(args.revision).name!=args.revision:
                    raise ValueError('invalid score revision name')
                dest=output/'scores'/args.revision
                dest.mkdir(parents=True,exist_ok=True)
            score(run,output,manifest,dest,receipt)


def read_imu(manifest):
    import rosbag
    stamps, values=[], []
    with rosbag.Bag(manifest['sequences']['medium']['bag']) as bag:
        for _,msg,_ in bag.read_messages(topics=[manifest['profile']['imu']]):
            a,w=msg.linear_acceleration,msg.angular_velocity
            values.append([w.x,w.y,w.z,a.x,a.y,a.z])
            stamps.append(msg.header.stamp.to_nsec())
    times=np.asarray(stamps,dtype=np.int64)
    if np.any(np.diff(times)<=0):
        raise ValueError('nonmonotone Medium IMU timestamps')
    return times,np.asarray(values)


def checked_capture(folder):
    record=c.read_json(folder/'replay.json')
    if not record.get('complete'):
        raise ValueError('incomplete replay: '+str(folder))
    return record


def verified_file(folder,hashes,name):
    path=folder/name
    if name not in hashes or not path.is_file() or c.sha(path)!=hashes[name]:
        raise ValueError('missing or changed evidence: '+str(path))
    return path


def freeze_reference(run):
    summary=c.read_json(run/'summary.json')
    if summary['manifest_sha256']!=c.sha(run/'manifest.json'):
        raise ValueError('baseline scoring manifest mismatch')
    files=('alignment.json','summary.json','on/run.json','on/optimized_trajectory.tum')
    return {name:c.sha(run/name) for name in files}


def archived_alignment(run,hashes):
    if not hashes: raise ValueError('no pre-search alignment binding')
    for name in hashes:
        verified_file(run,hashes,name)
    return c.read_json(run/'alignment.json')


def read_nodes(folder,track):
    # submaps.csv rounds epoch seconds. Recover the original timestamp from the
    # full-resolution raw track, checking both the time and the raw anchor position.
    nodes=[]
    with (folder/'submaps.csv').open() as f:
        for row in csv.DictReader(f):
            ident=int(row['id'])
            t=c.ns(row['timestamp'])
            xyz=[float(row['raw_'+k]) for k in 'xyz']
            nearby=np.flatnonzero(np.abs(track.times-t)<=5_100_000)
            hits=[i for i in nearby if np.linalg.norm(track.poses[i,:3,3]-xyz)<1e-6]
            if len(hits)!=1 or ident!=len(nodes):
                raise ValueError('ambiguous submap anchor '+str(ident))
            nodes.append((ident,int(track.times[hits[0]])))
    return nodes


def motion_plan(nodes,begin_ns,offsets):
    times=np.array([t for _,t in nodes],dtype=np.int64)
    used=set()
    rows=[]
    for offset in offsets:
        i=int(np.searchsorted(times,begin_ns+offset*c.NS))
        group=nodes[i:i+3]
        ids=[n for n,_ in group]
        row=dict(offset_s=offset)
        if len(group)!=3 or used.intersection(ids):
            row['reason']='missing or overlapping independent submaps'
        else:
            row.update(ids=ids,stamps_ns=[t for _,t in group])
            used.update(ids)
        rows.append(row)
    return rows


def query_gravity(stamp,track,imu_t,imu):
    lo,hi=np.searchsorted(imu_t,[stamp-c.NS,stamp],side='right')
    times=imu_t[lo:hi]
    if (len(times)<180 or np.max(np.diff(times))>50_000_000 or
            stamp-times[-1]>50_000_000 or times[0]-(stamp-c.NS)>50_000_000):
        raise ValueError('incomplete IMU gravity window')
    anchor=track.at(stamp)
    rotated=[]
    for t,acc in zip(times,imu[lo:hi,3:]):
        pose=track.at(t)
        if pose is None: raise ValueError('missing local odometry during gravity window')
        rotated.append(anchor[:3,:3].T@pose[:3,:3]@acc)
    gravity=-np.mean(rotated,axis=0)
    if not np.isfinite(gravity).all() or np.linalg.norm(gravity)<1e-3:
        raise ValueError('invalid estimated gravity')
    return gravity.tolist()


def match(output,manifest,prior,run,report_path):
    import tempfile
    if report_path.exists(): raise ValueError('matches already frozen in '+str(report_path))
    try:
        reference=freeze_reference(run)
        reference_error=None
    except (OSError,KeyError,ValueError) as exc:
        reference={}
        reference_error=str(exc)
    folder=output/'medium'
    files=checked_capture(folder)['files']
    track=c.read_tum(verified_file(folder,files,'raw_trajectory.tum'))
    verified_file(folder,files,'submaps.csv')
    nodes=read_nodes(folder,track)
    imu_t,imu=read_imu(manifest)
    plan=motion_plan(nodes,c.ns(manifest['sequences']['medium']['begin']),OFFSETS)
    params=manifest['effective']['medium']
    prefix='/laserMapping/localization/'
    cfg={k[len(prefix):]:v for k,v in params.items() if k.startswith(prefix)}
    for row in plan:
        if 'reason' in row: continue
        ids,times=row['ids'],row['stamps_ns']
        try:
            for ident in ids: verified_file(folder,files,'submaps/%d.pcd'%ident)
            anchor=track.at(times[0])
            row['cloud']=str(folder/'submaps'/('%d.pcd'%ids[0]))
            row['gravity']=query_gravity(times[0],track,imu_t,imu)
            row['verification']=[]
            for ident,t in zip(ids[1:],times[1:]):
                relative=np.linalg.inv(anchor)@track.at(t)
                row['verification'].append(dict(id=ident,cloud=str(folder/'submaps'/('%d.pcd'%ident)),
                                                relative=relative.tolist()))
            row['motion_to_next']=c.errors(np.eye(4),np.array(row['verification'][0]['relative']))
            if row['motion_to_next'][0]<=cfg['stationary_translation'] and row['motion_to_next'][1]<=cfg['stationary_rotation_deg']:
                row['reason']='no motion established by relative odometry'
        except (ValueError,OSError) as exc:
            row['reason']=str(exc)
    attempt=Path(tempfile.mkdtemp(prefix='search-',dir=output))
    plan_path=attempt/'queries.json'
    # Whitelist matcher settings. No sequence path, truth or world transform is sent to the worker.
    names=('frame_id map_sigma kiss_resolution fine_resolution query_radius tile_size tile_stride '
           'min_inliers min_query_points threads correspondence_distance overlap_min rmse_max gravity_max_deg '
           'observability_ratio verify_translation verify_rotation_deg ambiguity_overlap ambiguity_rmse match_timeout').split()
    c.write_json(plan_path,dict(map=str(prior),calibration_id=manifest['profile']['id'],
                                parameters={k:cfg[k] for k in names},queries=plan))
    binary=BIN/'ncd_motion_match'
    results=attempt/'results.yaml'
    with (attempt/'worker.log').open('w') as log:
        subprocess.run([str(binary),str(plan_path),str(results)],check=True,stdout=log,stderr=subprocess.STDOUT)
    rows=yaml.safe_load(results.read_text())
    if [r['offset_s'] for r in rows]!=list(OFFSETS):
        raise ValueError('worker output did not account for every planned query')
    seal=dict(attempt=attempt.name,plan=c.sha(plan_path),results=c.sha(results),binary=c.sha(binary),
              reference=reference,reference_error=reference_error,
              localization_library=c.sha(baseline.ROOT/'devel/lib/liblocalization.so'),
              replay=c.sha(folder/'replay.json'),protocol=c.sha(output/'protocol.json'))
    c.write_json(report_path,seal)


def stationarity(truth,easy,imu_t,imu,cfg):
    radius=cKDTree(easy.poses[:,:3,3]).query(truth.poses[:,:3,3])[0]
    limits=dict(translation_m=cfg['stationary_translation'],rotation_deg=cfg['stationary_rotation_deg'],
                gyro_mean=cfg['gyro_max'],gyro_std=cfg['gyro_std_max'],acc_std=cfg['acc_std_max'])
    fields=list(limits)
    measurements={k:[] for k in fields}
    rows=[]
    windows=covered=geometry=imu_ok=joint=0
    duration=c.ns(cfg['stationary_seconds'])
    for i,t in enumerate(truth.times):
        if truth.times[-1]-t<35*c.NS: break
        windows+=1
        j=int(np.searchsorted(truth.times,t+duration))
        if j>=len(radius) or not (radius[i:j+1]<=8).all(): continue
        covered+=1
        row=dict(start_ns=int(t))
        rows.append(row)
        if np.any(np.diff(truth.times[i:j+1])>c.MAX_GAP):
            row['reason']='reference gap'
            continue
        poses=truth.poses[i:j+1]
        d=np.linalg.norm(poses[:,:3,3]-poses[0,:3,3],axis=1).max()
        ang=np.degrees(Rotation.from_matrix(poses[0,:3,:3].T@poses[:,:3,:3]).magnitude()).max()
        row.update(translation_m=float(d),rotation_deg=float(ang))
        good=d<=limits['translation_m'] and ang<=limits['rotation_deg']
        geometry+=int(good)
        lo,hi=np.searchsorted(imu_t,[t,t+duration])
        part=imu[lo:hi]
        if (len(part)<max(3,.9*200*duration/c.NS) or not np.isfinite(part).all() or
                np.max(np.diff(imu_t[lo:hi]))>50_000_000):
            row['reason']='IMU gap'
        else:
            row.update(gyro_mean=float(np.linalg.norm(part[:,:3].mean(0))),
                       gyro_std=float(np.linalg.norm(part[:,:3].std(0))),
                       acc_std=float(np.linalg.norm(part[:,3:].std(0))))
            ok=all(row[name]<=limits[name] for name in fields[2:])
            imu_ok+=int(ok)
            joint+=int(good and ok)
        for name in fields:
            if name in row: measurements[name].append(row[name])
    metrics={}
    for name,values in measurements.items():
        metrics[name]=dict(evaluated=len(values),missing=covered-len(values),limit=limits[name],
                           passed=sum(v<=limits[name] for v in values),
                           min=min(values) if values else None,median=float(np.median(values)) if values else None)
    return dict(windows=windows,covered=covered,geometry_pass=geometry,imu_pass=imu_ok,joint_pass=joint,
                metrics=metrics,rows=rows)


def axis_report(track, truth, split):
    """Fit on first-lap positions; evaluate all components in the survey world frame."""
    matched=[(int(t),p,g) for t,p in zip(track.times,track.poses)
             for g in [truth.at(t)] if g is not None]
    fit=[(p,g) for t,p,g in matched if t<split]
    transform=c.fit_rigid([p[:3,3] for p,_ in fit],[g[:3,3] for _,g in fit])
    report={'excluded':len(track.times)-len(matched),'T_world_map':transform.tolist()}
    for label,second in [('fit',False),('holdout',True)]:
        subset=[(p,g) for t,p,g in matched if (t>=split)==second]
        if not subset:
            raise ValueError('no reference matches for '+label)
        estimates=np.array([transform@p for p,_ in subset])
        reference=np.array([g for _,g in subset])
        residual=estimates[:,:3,3]-reference[:,:3,3]
        angles=Rotation.from_matrix(reference[:,:3,:3].transpose(0,2,1)@estimates[:,:3,:3])
        measures=dict(xyz_m=np.linalg.norm(residual,axis=1),xy_m=np.linalg.norm(residual[:,:2],axis=1),
                      abs_z_m=np.abs(residual[:,2]),rotation_deg=np.degrees(angles.magnitude()))
        report[label]=dict(count=len(subset),p95={k:float(np.percentile(v,95)) for k,v in measures.items()})
    return report


def ablation_ids(name):
    prefix,a,b=name.split('_')
    if prefix!='single': raise ValueError('invalid ablation id '+name)
    return [[int(a),int(b)]]


def edge_ids(folder):
    with (folder/'graph_edges.csv').open() as stream:
        return sorted([int(r['a']),int(r['b'])] for r in csv.DictReader(stream) if int(r['loop']))


def easy_diagnostics(run,output,manifest,truth):
    folder=output/'easy'
    files=checked_capture(folder)['files']
    variants={'raw':'raw_trajectory.tum','online_final':'optimized_trajectory.tum',
              'none':'ablation/none.tum','all':'ablation/all.tum'}
    issues=[]
    edges=None
    try:
        verified_file(folder,files,'graph_edges.csv')
        edges=edge_ids(folder)
    except (ValueError,OSError,KeyError) as exc:
        issues.append(str(exc))
    singles={Path(name).stem for name in files if name.startswith('ablation/single_')}
    if edges is not None:
        singles.update('single_%d_%d'%(a,b) for a,b in edges)
    for name in sorted(singles):
        variants[name]='ablation/'+name+'.tum'
    rows={}
    times=None
    for key,name in variants.items():
        try:
            path=verified_file(folder,files,name)
            track=c.read_tum(path)
            if times is not None and not np.array_equal(times,track.times):
                raise ValueError('different frame timestamps in '+str(path))
            times=track.times
            rows[key]=axis_report(track,truth,manifest['split_ns'])
            rows[key]['sha256']=files[name]
            if key.startswith('single_'):
                rows[key]['retained_edges']=ablation_ids(key)
            elif key in ('all','none'):
                rows[key]['retained_edges']=edges if key=='all' else []
        except (ValueError,KeyError,OSError) as exc:
            rows[key]={'reason':str(exc)}
    try:
        original=edge_ids(run/'on')
    except (ValueError,KeyError,OSError) as exc:
        original=None
        issues.append(str(exc))
    return dict(replay_edges=edges,baseline_edges=original,
                same_edge_ids=edges==original if edges is not None and original is not None else None,
                issues=issues,axes='survey world; horizontal XY and absolute Z in metres, rotation degrees',
                variants=rows)


def grade_pose(geometry,estimate,reference,fit):
    result=dict(accuracy='UNSCORABLE',diagnostic_error=None,reason=None)
    if reference is None or fit.get('transform') is None:
        result['reason']='missing independent reference or world alignment'
        return result
    if estimate is not None:
        result['diagnostic_error']=list(c.errors(reference,np.asarray(fit['transform'])@estimate))
    if not fit.get('usable'):
        result['reason']=fit.get('reason','independent Easy alignment unusable')
        return result
    support=np.asarray(fit['support'])
    if not len(support) or np.min(np.linalg.norm(support-reference[:3,3],axis=1))>8:
        result['reason']='no local Easy holdout support'
        return result
    if not geometry or estimate is None:
        return dict(result,accuracy='NO_VERIFIED_POSE',reason='no geometrically verified pose')
    distance,angle=result['diagnostic_error']
    result['accuracy']='CORRECT' if distance<=.5 and angle<=5 else 'WRONG'
    return result


def scored_queries(output,truth,fit,seal):
    folder=output/seal['attempt']
    for path,key in [(folder/'queries.json','plan'),(folder/'results.yaml','results'),
                     (output/'medium/replay.json','replay'),(output/'protocol.json','protocol')]:
        if c.sha(path)!=seal[key]:
            raise ValueError('frozen search evidence changed: '+str(path))
    files=checked_capture(output/'medium')['files']
    planned=c.read_json(folder/'queries.json')['queries']
    results=yaml.safe_load((folder/'results.yaml').read_text())
    if ([r['offset_s'] for r in planned]!=list(OFFSETS) or
            [r['offset_s'] for r in results]!=list(OFFSETS)):
        raise ValueError('query roster differs from protocol')
    rows=[]
    for plan,actual in zip(planned,results):
        stamp=plan.get('stamps_ns',[None])[0]
        candidate=actual.get('candidate',{})
        pose=c.rigid(candidate['pose']) if candidate.get('success') else None
        checks=actual.get('verification',[])
        expected=plan.get('ids',[])[1:]
        passed=bool(pose is not None and len(expected)==2 and [v['id'] for v in checks]==expected
                    and all(v['consistent'] for v in checks))
        if passed!=actual['geometry_pass']:
            raise ValueError('inconsistent geometry verdict at '+str(plan['offset_s']))
        issue=None
        if 'candidate' in actual:
            try:
                for ident in plan['ids']:
                    verified_file(output/'medium',files,'submaps/%d.pcd'%ident)
            except (ValueError,OSError,KeyError) as exc:
                issue=str(exc)
        grade=grade_pose(passed,pose,truth.at(stamp) if stamp is not None and truth is not None else None,fit)
        if issue:
            grade.update(accuracy='UNSCORABLE',reason=issue)
            actual=dict(actual,recorded_geometry_pass=passed,geometry_pass=False,evidence_issue=issue)
        if 'candidate' not in actual:
            grade.update(accuracy='UNSCORABLE',reason=actual.get('reason','incomplete query evidence'))
        rows.append(dict(actual,accuracy=grade['accuracy'],accuracy_reason=grade['reason'],
                         diagnostic_error=grade['diagnostic_error'],ids=plan.get('ids',[]),
                         anchor_ns=stamp,motion_to_next=plan.get('motion_to_next')))
    n=len(rows)
    correct=sum(r['accuracy']=='CORRECT' for r in rows)
    unscorable=sum(r['accuracy']=='UNSCORABLE' for r in rows)
    verified=sum(r['geometry_pass'] for r in rows)
    return dict(planned=n,searched=sum('candidate' in r for r in rows),geometry_verified=verified,
                geometry_rate=verified/n,certified_correct=correct,unscorable=unscorable,
                certified_success_rate=None if unscorable else correct/n,queries=rows)


def score(run,output,manifest,dest,receipt):
    issues={}
    base={}
    truth={}
    for key,seq in manifest['sequences'].items():
        try:
            path=Path(seq['gt'])
            if c.sha(path)!=manifest['files'][str(path)]:
                raise ValueError('changed reference: '+str(path))
            base[key]=c.read_gt(path,np.eye(4))
            truth[key]=c.Trajectory(base[key].times,base[key].poses@c.rigid(manifest['T_base_imu']))
        except (OSError,ValueError,KeyError) as exc:
            issues[key+'_reference']=str(exc)
    seal={}
    try:
        seal=c.read_json(receipt)
        _,identity=baseline.frozen_map(run,manifest)
        if identity!=c.read_json(output/'protocol.json')['map']:
            raise ValueError('baseline fixed map identity changed')
        fit=archived_alignment(run,seal.get('reference',{}))
    except (OSError,ValueError,KeyError) as exc:
        fit=dict(usable=False,reason=str(exc))
    try:
        queries=scored_queries(output,truth.get('medium'),fit,seal)
    except (OSError,ValueError,KeyError) as exc:
        issues['motion']=str(exc)
        queries=dict(planned=len(OFFSETS),searched=None,geometry_verified=None,geometry_rate=None,
                     certified_correct=None,certified_success_rate=None,unscorable=len(OFFSETS),
                     queries=[dict(offset_s=t,accuracy='UNSCORABLE',reason=str(exc)) for t in OFFSETS])
    try:
        easy=easy_diagnostics(run,output,manifest,truth['easy'])
    except (OSError,ValueError,KeyError) as exc:
        easy=dict(reason=str(exc))
    windows=[]
    try:
        bag=manifest['sequences']['medium']['bag']
        if c.sha(bag)!=manifest['files'][bag]: raise ValueError('changed Medium bag')
        imu_t,imu=read_imu(manifest)
        stats=stationarity(base['medium'],base['easy'],imu_t,imu,manifest['start_selection']['settings'])
        windows=stats.pop('rows')
    except (OSError,ValueError,KeyError) as exc:
        stats=dict(reason=str(exc))
    report=dict(protocol=1,versions=dict(python=sys.version.split()[0],numpy=np.__version__,scipy=scipy.__version__),
                baseline_manifest_sha256=c.sha(run/'manifest.json'),issues=issues,
                baseline_map=c.read_json(output/'protocol.json')['map'],inputs={
                    'match_file':receipt.name,'match':c.sha(receipt) if receipt.is_file() else None,
                    'baseline_reference':seal.get('reference',{}),
                    'research_scorer':c.sha(Path(__file__)),'reference_geometry':c.sha(Path(c.__file__))},
                stationary=stats,easy=easy,motion=queries,
                alignment={k:fit[k] for k in ('usable','reason','fit_p95','holdout_p95') if k in fit},
                baseline_static_starts=len(manifest['starts']))
    window_path=dest/'stationary_windows.json'
    summary_path=dest/'research_summary.json'
    if window_path.exists() and c.read_json(window_path)!=windows:
        raise ValueError('stationary evidence changed; use a new score --revision')
    if not window_path.exists():
        c.write_json(window_path,windows)
    report['inputs']['stationary_windows']=c.sha(window_path)
    if summary_path.exists() and c.read_json(summary_path)!=report:
        raise ValueError('score changed; use a new score --revision')
    if not summary_path.exists():
        c.write_json(summary_path,report)
    print('geometry verified %s/%d; certified success rate %s'%(
        queries['geometry_verified'],queries['planned'],queries['certified_success_rate']))


if __name__=='__main__':
    try:
        main()
    except (OSError,ValueError,KeyError,subprocess.SubprocessError) as exc:
        print('NCD research:',exc,file=sys.stderr)
        sys.exit(2)
