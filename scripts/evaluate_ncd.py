#!/usr/bin/python3
"""Prepare, replay and independently score the NCD Collection 1 Quad sequences."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import hashlib
import scipy
import yaml
import numpy as np

import ncd_common as c
import ncd_easy as easy
import ncd_medium as medium
from ncd_inputs import SEQUENCES, inspect_bag, select_starts, sensor_profile

ROOT=Path(__file__).resolve().parents[1]
CONFIG=ROOT/'src/sa_livo/config'
DATA_ERRORS=(OSError,ValueError,KeyError,TypeError,IndexError)


def sensor_env():
    env=os.environ.copy()
    env['ROS_PACKAGE_PATH']=str(ROOT/'src')+':'+env.get('ROS_PACKAGE_PATH','/opt/ros/noetic/share')
    return env


def launch_args(cam,path,bag=None,loop=False,prior=None,sim=False,tracking_image_rate_hz=None):
    args = ['roslaunch','sa_livo','ncd.launch','camera:='+cam,'output_dir:='+str(path),
            'loop_enabled:='+str(loop).lower(),'map_path:='+str(prior or ''),
            'direct_bag_path:='+str(bag or ''),'use_sim_time:='+str(sim).lower()]
    if tracking_image_rate_hz is not None:
        args.append('localization_img_rate_hz:='+str(tracking_image_rate_hz))
    return args


def effective(args):
    return yaml.safe_load(subprocess.check_output([args[0],'--dump-params',*args[1:]],
                                                  env=sensor_env(),text=True))


def merged_config_hash(params):
    return hashlib.sha256(json.dumps(params,sort_keys=True).encode()).hexdigest()


def scoring_protocol():
    modules=[Path(__file__),*sorted(Path(__file__).parent.glob('ncd_*.py'))]
    return dict(version=1,modules={p.name:c.sha(p) for p in modules},
                python=sys.version.split()[0],numpy=np.__version__,scipy=scipy.__version__,
                acceptance=dict(gt_gap_s=.2,alignment_p95_m=.1,alignment_p95_deg=1,
                                support_radius_m=8,position_m=.5,angle_deg=5,
                                first_fix_s=30,stable_s=5,pose_interval_s=.5,
                                minimum_starts=3,minimum_success=.8,
                                minimum_recall=.5,maximum_false_fixes=0,
                                fit_min_noncollinear=3,maximum_false_edges=0))


def bind_protocol(run,m,output):
    binding=dict(manifest=c.sha(run/'manifest.json'),scorer=scoring_protocol(),
                 experiment_thresholds=m['thresholds'])
    if output==run and 'scoring_protocol' in m and m['scoring_protocol']!=binding['scorer']:
        raise ValueError('scorer differs from preparation; use score --revision NAME')
    stamp=output/'score_protocol.json'
    if stamp.exists():
        if c.read_json(stamp)!=binding:
            raise ValueError('scoring protocol changed; use a new --revision NAME')
    else:
        c.write_json(stamp,binding)
    return merged_config_hash(binding)


def source_identity():
    files=[]
    for pkg in ('sa_livo','btc_descriptor','kiss_matcher','rpg_vikit'):
        for p in sorted((ROOT/'src'/pkg).rglob('*')):
            if p.suffix in ('.h','.hpp','.cpp','.cc','.cmake') or p.name=='CMakeLists.txt':
                if 'Log' not in p.parts and p.is_file():
                    files.append((str(p.relative_to(ROOT)),c.sha(p)))
    return merged_config_hash(files)


def prepare(args):
    run=args.run
    c.new_dir(run)
    profile=sensor_profile(args.camera)
    files={}
    sequences={}
    def register(path):
        path=Path(path).resolve()
        files[str(path)]=c.sha(path)
        return str(path)
    for kind,name in SEQUENCES.items():
        folder=args.dataset/name
        bag=register(folder/(name+'.bag'))
        gt=register(folder/('gt-nc-quad-'+kind+'.csv'))
        sequences[kind]=dict(bag=bag,gt=gt,**inspect_bag(bag,profile))
    rig=None
    rig_error=None
    try:
        rig_path=register(args.rig)
        if args.rig.name=='halo.urdf.xacro':
            register(args.rig.with_name('alphasense.urdf.xacro'))
        rig=c.base_imu(rig_path)
    except DATA_ERRORS as e:
        rig_error=str(e)
    files_used=[CONFIG/'ncd.yaml',CONFIG/('camera_ncd.yaml' if args.camera=='cam0' else 'camera_ncd_cam3.yaml'),
                CONFIG/'btc_loop.yaml',CONFIG/'localization.yaml',ROOT/'src/btc_descriptor/config/config_indoor.yaml',
                ROOT/'src/btc_descriptor/config/config_relocalization.yaml']
    for name in ('ncd','localization','mapping_livo_loop'):
        files_used.append(ROOT/'src/sa_livo/launch'/(name+'.launch'))
    for p in files_used: register(p)
    # Use Base reference for independent route segmentation; retain its convention explicitly.
    raw={k:c.read_gt(v['gt'],np.eye(4)) for k,v in sequences.items()}
    split=c.ns(args.split) if args.split else easy.lap_boundary(raw['easy'])
    if not raw['easy'].times[0]<split<raw['easy'].times[-1]:
        raise ValueError('split outside Easy truth')
    cfg=yaml.safe_load((CONFIG/'localization.yaml').read_text())['localization']
    selection={}
    starts=select_starts(sequences['medium']['bag'],profile,raw['medium'],raw['easy'],cfg,selection)
    params={}
    for key in ('off','on','medium'):
        prior=run/'on'/'optimized_map.pcd' if key=='medium' else None
        cmd=launch_args(args.camera,run/key,None if prior else sequences['easy']['bag'],key=='on',prior,bool(prior))
        params[key]=effective(cmd)
        pp=params[key]
        for topic,param in [('image','img_topic'),('lidar','lid_topic'),('imu','imu_topic')]:
            if pp['/laserMapping/common/'+param]!=profile[topic]: raise ValueError('profile/parameter mismatch')
        if pp['/laserMapping/localization/calibration_id']!=profile['id']: raise ValueError('calibration mismatch')
    manifest=dict(protocol=1,scoring_protocol=scoring_protocol(),profile=profile,sequences=sequences,files=files,effective=params,
                  source_sha256=source_identity(),rig_source=str(args.rig.resolve()),rig_error=rig_error,
                  T_base_imu=None if rig is None else rig.tolist(),split_ns=split,starts=starts,
                  start_selection={'min_followup_s':35,'easy_radius_m':8,'settings':cfg},
                  thresholds=dict(clock_wait_s=args.clock_wait,gt_max_gap_s=.2,loop_distance_m=8,
                                  separation_s=30,voxel_m=.2,neighbor_m=.4,bidirectional_min=.35,
                                  max_position_m=.5,max_angle_deg=5,recall_min=.5,head_allow_s=5,tail_allow_s=1))
    c.write_json(run/'manifest.json',manifest)
    c.write_json(run/'manifest.sha256.json',c.sha(run/'manifest.json'))
    c.write_json(run/'selection.json',selection)
    print('Prepared',run,'independent stationary starts:',len(starts),'split_ns:',split,flush=True)


def load_manifest(run):
    if c.sha(run/'manifest.json')!=c.read_json(run/'manifest.sha256.json'):
        raise ValueError('manifest hash mismatch')
    return c.read_json(run/'manifest.json')


def input_problems(m):
    problems={'easy':[],'medium':[]}
    for path,digest in m['files'].items():
        try:
            if c.sha(path)==digest: continue
            reason='input hash mismatch: '+path
        except OSError as e:
            reason=str(e)
        medium_only=path in (m['sequences']['medium']['bag'],m['sequences']['medium']['gt'])
        medium_only |= Path(path).name in ('localization.yaml','localization.launch')
        for kind in (('medium',) if medium_only else ('easy','medium')):
            problems[kind].append(reason)
    return problems


def verified_params(cmd,expected,allowed):
    params=effective(cmd)
    keys=set(params)|set(expected)
    mismatches=[k for k in keys if k not in allowed and params.get(k)!=expected.get(k)]
    if mismatches: raise ValueError('changed effective parameters: '+str(sorted(mismatches)))
    return params


def map_runs(run,m,modes):
    if source_identity()!=m['source_sha256']: raise ValueError('source snapshot changed')
    failures=[]
    for key in modes:
        folder=run/key
        c.new_dir(folder)
        cmd=launch_args(m['profile']['camera'],folder,m['sequences']['easy']['bag'],key=='on')
        record=dict(command=cmd,complete=False)
        try:
            pp=verified_params(cmd,m['effective'][key],set())
            record['params_sha256']=merged_config_hash(pp)
            with (folder/'launch.log').open('w') as log:
                proc=subprocess.run(cmd,env=sensor_env(),stdout=log,stderr=subprocess.STDOUT)
            record['exit_code']=proc.returncode
            content=(folder/'launch.log').read_text(errors='replace')
            record['complete']=(proc.returncode==0 and '[ DIRECT BAG ] finished:' in content and
                                'process has finished cleanly' in content and (folder/'raw_trajectory.tum').is_file())
            if key=='on' and record['complete']:
                record['map']=c.map_identity(folder/'optimized_map.pcd',m['profile']['id'])
        except (subprocess.SubprocessError,*DATA_ERRORS) as e:
            record['error']=str(e)
        c.write_json(folder/'run.json',record)
        if not record['complete']: failures.append(key)
        print(key,'completed' if record['complete'] else 'incomplete',flush=True)
    return not failures


def frozen_map(run,m):
    prior=run/'on/optimized_map.pcd'
    run_info=c.read_json(run/'on/run.json')
    if not run_info.get('complete') or 'map' not in run_info:
        raise ValueError('no frozen Easy map')
    return prior,c.map_identity(prior,m['profile']['id'],run_info['map'])


def frozen_labels(run,m,ref,output):
    on=run/'on'
    path=output/'easy_labels.json'
    seal=output/'easy_labels.sha256.json'
    sources=[on/'submaps.csv',on/'backend_summary.json',*sorted((on/'submaps').glob('*.pcd'))]
    binding={str(p.relative_to(run)):c.sha(p) for p in sources}
    binding['manifest']=c.sha(run/'manifest.json')
    binding['labeler']=c.sha(Path(easy.__file__))
    binding['geometry']=c.sha(Path(c.__file__))
    if path.exists() or seal.exists():
        if c.sha(path)!=c.read_json(seal): raise ValueError('frozen query labels changed')
        labels=c.read_json(path)
        if labels['inputs']!=binding: raise ValueError('frozen label inputs changed')
        return labels
    labels=easy.freeze_labels(on,ref,m['split_ns'])
    labels['inputs']=binding
    c.write_json(path,labels)
    c.write_json(seal,c.sha(path))
    return labels


def verdicts(loop,loc):
    return dict(loop=loop['verdict'],localization=loc['verdict'])


def score(run,m,problems,output):
    from ncd_replay import score_attempt
    protocol_id=bind_protocol(run,m,output)
    loop={'verdict':'INSUFFICIENT'}
    alignment={'usable':False,'reason':'missing Easy map/reference alignment'}
    loc_errors=list(problems['medium'])
    ref=None
    med=None
    try:
        if problems['easy']:
            raise ValueError('; '.join(problems['easy']))
        if m['T_base_imu'] is not None:
            ref=c.read_gt(m['sequences']['easy']['gt'],c.rigid(m['T_base_imu']))
        else:
            loc_errors.append(m['rig_error'])
        on=run/'on'
        split=m['split_ns']
        cover={}
        tracks={}
        for mode,file in [('on','optimized_trajectory.tum'),('off','raw_trajectory.tum')]:
            try:
                if ref is None: raise ValueError('missing Base to IMU transform')
                track=c.read_tum(run/mode/file)
                cover[mode]=easy.coverage(track,ref,split)
                cover[mode]['complete']=bool(c.read_json(run/mode/'run.json')['complete'])
                tracks[mode]=track
            except DATA_ERRORS as e:
                cover[mode]=dict(ok=False,complete=False,reason=str(e),
                                 missing_ns=[int(ref.times[0]),int(ref.times[-1])] if ref is not None else None)
        if 'on' in tracks:
            try:
                alignment=c.align_easy(tracks['on'],ref,split)
            except DATA_ERRORS as e:
                alignment['reason']=str(e)
        try:
            if not all(v['ok'] and v['complete'] for v in cover.values()):
                raise ValueError('two-lap trajectory comparison unavailable; see time_coverage')
            comparison=easy.compare_tracks(tracks['off'],tracks['on'],ref)
        except DATA_ERRORS as e:
            comparison={'reason':str(e)}
        labels=frozen_labels(run,m,ref,output)
        loop=easy.score_graph(on,labels,cover['on']['ok'] and cover['on']['complete'])
        loop.update(trajectories=comparison,time_coverage=cover,label_file="easy_labels.json")
    except DATA_ERRORS as e:
        loop['reason']=str(e)
    try:
        if loc_errors: raise ValueError('unusable localization inputs')
        if m['T_base_imu'] is not None:
            med=c.read_gt(m['sequences']['medium']['gt'],c.rigid(m['T_base_imu']))
        _,ident=frozen_map(run,m)
    except DATA_ERRORS as e:
        ident=None
        loc_errors.append(str(e))
    c.write_json(output/'alignment.json',alignment)
    attempts=[]
    for trial in sorted((run/'medium').glob('*/attempt-*'),key=lambda p:p.name):
        try:
            result=score_attempt(trial,m,alignment,med,ident)
        except DATA_ERRORS as e:
            result=dict(start=trial.parent.name,verdict='INSUFFICIENT',reason=str(e))
        result['directory']=str(trial.relative_to(run))
        attempts.append(result)
    loc=medium.aggregate([r['id'] for r in m['starts']],attempts)
    loc['reasons']=loc_errors+([] if alignment['usable'] else [alignment.get('reason','bad alignment')])
    if not attempts: loc['reasons'].append('no Medium trial evidence')
    c.write_json(output/'loop.json',loop)
    c.write_json(output/'localization.json',loc)
    summary=dict(protocol=m['protocol'],protocol_sha256=protocol_id,manifest_sha256=c.sha(run/'manifest.json'),verdicts=verdicts(loop,loc),
                 loop={k:v for k,v in loop.items() if k not in ('queries','edges')},
                 localization={k:v for k,v in loc.items() if k!='attempts'},
                 details=['loop.json','localization.json','alignment.json'])
    c.write_json(output/'summary.json',summary)
    print(json.dumps(summary['verdicts']))
    return 1 if 'FAIL' in summary['verdicts'].values() else (2 if 'INSUFFICIENT' in summary['verdicts'].values() else 0)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='stage',required=True)
    prep=sub.add_parser('prepare')
    prep.add_argument('--dataset',type=Path,default=ROOT/'dataset')
    prep.add_argument('--rig',type=Path,default=ROOT/'.deps/src/halo_description/urdf/halo.urdf.xacro')
    prep.add_argument('--camera',choices=['cam0','cam3'],default='cam0')
    prep.add_argument('--split',help='absolute Easy second lap start, seconds')
    prep.add_argument('--clock-wait',type=float,default=5.)
    mapping=sub.add_parser('mapping')
    mapping.add_argument('--mode',choices=['both','off','on'],default='both')
    loc=sub.add_parser('localize')
    loc.add_argument('--start',default='all',help='all, full or a frozen static_... ID')
    scoring=sub.add_parser('score')
    scoring.add_argument('--revision',help='separate output name for a new scoring protocol')
    for p in (prep,mapping,loc,scoring): p.add_argument('--run',type=Path,required=True)
    args=parser.parse_args()
    args.run=args.run.resolve()
    try:
        if args.stage=='prepare':
            if not np.isfinite(args.clock_wait) or args.clock_wait<=0: raise ValueError('invalid clock wait')
            prepare(args)
            return 0
        with (args.run/'.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            m=load_manifest(args.run)
            problems=input_problems(m)
            if args.stage=='mapping':
                if problems['easy']: raise ValueError('; '.join(problems['easy']))
                return 0 if map_runs(args.run,m,['off','on'] if args.mode=='both' else [args.mode]) else 2
            if args.stage=='localize':
                if problems['medium']: raise ValueError('; '.join(problems['medium']))
                from ncd_replay import localize
                return localize(args.run,m,args.start)
            output=args.run
            if args.revision:
                if args.revision in ('.','..') or Path(args.revision).name!=args.revision:
                    raise ValueError('use a single revision name')
                output=output/'rescored'/args.revision
                output.mkdir(parents=True,exist_ok=True)
            return score(args.run,m,problems,output)
    except (subprocess.SubprocessError,*DATA_ERRORS) as e:
        print('NCD:',e,file=sys.stderr)
        return 2


if __name__=='__main__':
    sys.exit(main())
