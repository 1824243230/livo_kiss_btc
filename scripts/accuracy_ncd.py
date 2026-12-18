#!/usr/bin/python3
"""Run the frozen NCD accuracy experiments in isolated directories."""
import argparse
import csv
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

import evaluate_ncd as baseline
import ncd_common as c
import research_ncd as research

CAM0_SHIFT = 0.0018008003299918548
OFFICIAL_SHA = 'e492a602b281cc758f5f701e7e3a5c20804cfdedc6e62024dc04509937eaf084'
ROOT = baseline.ROOT
BIN = ROOT / 'devel/lib/sa_livo'
PACKAGE = ROOT / 'src/sa_livo'
CASES = ('base','shift','no_visual','lio','stationary','original_graph','shift_graph','weighted','medium')
GRID_PROTOCOL = dict(offsets=[20,65,110,155], archive_budget=30., slow_budget=90.,
                     min_travel_m=5., min_turn_deg=20., position_m=.10, rotation_deg=1.,
                     positive_translation=.5, positive_rotation=5., max_support_m=8.,
                     loop_weight=.25, real_control_offset_s=40)


def attempt_dir(root, label):
    return Path(tempfile.mkdtemp(dir=root, prefix=label+'-'))


def check_pair(mapping, query):
    for key in ('calibration','frontend'):
        if not mapping.get(key) or mapping[key] != query.get(key):
            raise ValueError('map/query mismatch: '+key)


def compare_parameters(first, second, allowed):
    differences={k:[first.get(k),second.get(k)] for k in sorted(set(first)|set(second))
                 if first.get(k)!=second.get(k)}
    unexpected=set(differences)-{'/laserMapping/'+k for k in allowed}
    if unexpected:
        raise ValueError('unexpected effective parameter changes: '+str(sorted(unexpected)))
    return differences


def check_camera(path, shift):
    maximum = 0
    count = 0
    with path.open() as stream:
        for row in csv.DictReader(stream):
            err = abs(int(row['sync_ns'])-int(row['header_ns'])-round(shift*c.NS))
            maximum = max(maximum,err)
            count += 1
    if not count or maximum > 1000:
        raise ValueError('incorrect camera measurement time')
    return dict(samples=count, max_error_ns=maximum)


def same_events(left, right):
    return bool(left) and left == right


def stationary_prefix(times, imu):
    if len(times)<2 or times[-1]-times[0]<c.NS or np.max(np.diff(times))>50_000_000:
        return dict(eligible=False,reason='insufficient continuous IMU coverage')
    gyro=np.linalg.norm(imu[:,:3],axis=1)
    acc=imu[:,3:]
    deviation=float(np.sqrt(np.mean(np.sum((acc-acc.mean(axis=0))**2,axis=1))))
    norm=float(np.linalg.norm(acc.mean(axis=0)))
    ok=bool(gyro.max()<=.05 and deviation<=.10 and abs(norm-9.81)<=.5)
    return dict(eligible=ok,gyro_max=float(gyro.max()),acc_std=deviation,mean_acc_norm=norm,
                reason=None if ok else 'moving or noisy initialization window')


def compare_tracks(tracks, truth, grid, split):
    missing={k:0 for k in tracks}
    samples=[]
    for stamp in grid:
        ref=truth.at(stamp)
        poses={k:v.at(stamp) for k,v in tracks.items()}
        for k,p in poses.items():
            missing[k]+=int(p is None)
        if ref is not None and all(p is not None for p in poses.values()):
            samples.append((int(stamp),ref,poses))
    fits=[r for r in samples if r[0]<split]
    hold=[r for r in samples if r[0]>=split]
    result=dict(grid_count=len(grid),missing=missing,reference_missing=sum(truth.at(t) is None for t in grid),
                common_ns=[r[0] for r in samples],variants={})
    if len(fits)<3 or not hold:
        result['reason']='insufficient paired coverage'
        return result
    for name in tracks:
        try:
            align=c.fit_rigid([p[name][:3,3] for _,_,p in fits],[r[:3,3] for _,r,_ in fits])
        except (ValueError,np.linalg.LinAlgError) as exc:
            result['variants']={}
            result['reason']='unusable common fit for '+name+': '+str(exc)
            return result
        entry={'T_world_map':align.tolist()}
        for label,points in [('fit',fits),('holdout',hold)]:
            est=align@np.array([p[name] for _,_,p in points])
            ref=np.array([r for _,r,_ in points])
            delta=est[:,:3,3]-ref[:,:3,3]
            angle=Rotation.from_matrix(ref[:,:3,:3].transpose(0,2,1)@est[:,:3,:3]).magnitude()
            entry[label]=dict(count=len(points),signed_z_median=float(np.median(delta[:,2])),
                abs_z_p95=float(np.percentile(abs(delta[:,2]),95)),
                xy_p95=float(np.percentile(np.linalg.norm(delta[:,:2],axis=1),95)),
                xyz_p95=float(np.percentile(np.linalg.norm(delta,axis=1),95)),
                rotation_p95=float(np.percentile(np.degrees(angle),95)))
        result['variants'][name]=entry
    common={k:np.asarray(result['variants'][k]['T_world_map']) for k in tracks}
    if 'base' in tracks:
        contrasts={}
        for left,right in [('base','shift'),('shift','no_visual'),('shift','lio')]:
            if left not in tracks or right not in tracks:continue
            delta=np.array([(common[right]@p[right])[:3,3]-(common[left]@p[left])[:3,3] for _,_,p in hold])
            contrasts[left+'_to_'+right]=dict(paired_count=len(delta),median_signed_z=float(np.median(delta[:,2])),
                delta_p95={k:result['variants'][right]['holdout'][k]-result['variants'][left]['holdout'][k]
                        for k in ('xy_p95','abs_z_p95','xyz_p95','rotation_p95')})
        result['paired_differences']=contrasts
    return result


def read_protocol(out):
    path=out/'protocol.json'
    if c.sha(path)!=(out/'protocol.sha256').read_text().strip():
        raise ValueError('modified experimental protocol')
    return c.read_json(path)


def init(out, run, study, official):
    if c.sha(official)!=OFFICIAL_SHA or yaml.safe_load(official.read_text())['cam0']['timeshift_cam_imu']!=CAM0_SHIFT:
        raise ValueError('unrecognized official cam0 calibration')
    if any(out==p or p in out.parents or out in p.parents for p in (run,study)):
        raise ValueError('use a separate workspace for accuracy results')
    m=baseline.load_manifest(run)
    if m['profile']['camera']!='cam0' or any(baseline.input_problems(m).values()):
        raise ValueError('original run input identity mismatch')
    baseline.frozen_map(run,m)
    c.new_dir(out)
    shutil.copyfile(official,out/'camchain-imucam.yaml')
    deps={str(p):c.sha(p) for p in (run/'manifest.json',run/'rescored/final/summary.json',
          run/'rescored/final/alignment.json',study/'research_summary.json',study/'match-bound.json',
          study/'medium/replay.json',out/'camchain-imucam.yaml')}
    protocol=dict(version=1,run=str(run),study=str(study),rules=GRID_PROTOCOL,dependencies=deps,
                  cases=list(CASES),cam0_shift=CAM0_SHIFT,original_profile=m['profile'])
    c.write_json(out/'protocol.json',protocol)
    (out/'protocol.sha256').write_text(c.sha(out/'protocol.json')+'\n')


def identity(case):
    return dict(calibration='ncd2021_c1' if case in ('base','original_graph') else 'ncd2021_c1_cam0_shift',
                frontend={'no_visual':'visual_zero','lio':'native_lio','stationary':'stationary'}.get(case,'joint'))


def replay(out, case, *, partition=None, source=None):
    plan=read_protocol(out)
    if case not in plan['cases']: raise ValueError('unknown frozen case')
    run=Path(plan['run'])
    m=baseline.load_manifest(run)
    ident=identity(case)
    sequence='medium' if case=='medium' else 'easy'
    graph=case in ('original_graph','shift_graph','weighted','medium')
    folder=attempt_dir(out if partition is None else partition,case)
    receipt=dict(case=case,sequence=sequence,complete=False,identity=ident,protocol=c.sha(out/'protocol.json'))
    c.write_json(folder/'replay.json',receipt)
    for file,digest in plan['dependencies'].items():
        if c.sha(Path(file))!=digest: raise ValueError('changed input: '+file)
    bag=m['sequences'][sequence]['bag']
    if c.sha(Path(bag))!=m['files'][bag]: raise ValueError('changed bag')
    input_digest=m['files'][bag]
    if source is not None:
        bag=str(source)
        input_digest=c.sha(source)
    expected=dict(m['effective']['on' if graph else 'off'])
    switch={
        'evaluation/output_dir':str(folder),'common/direct_bag_path':bag,
        'time_offset/img_time_offset':0. if case in ('base','original_graph') else CAM0_SHIFT,
        'common/img_en':int(case!='lio'),'localization/calibration_id':ident['calibration'],
        'evaluation/accuracy_trace':True,'evaluation/zero_visual':case=='no_visual',
        'evaluation/accuracy_graph':graph,'evaluation/loop_weight':.25 if case=='weighted' else 1.}
    if case=='stationary':switch['imu/stationary_init']=True
    expected.update({'/laserMapping/'+k:v for k,v in switch.items()})
    params={k[len('/laserMapping/'):]:v for k,v in expected.items() if k.startswith('/laserMapping/')}
    with (folder/'launch.yaml').open('w') as f: yaml.safe_dump(params,f)
    cmd=['roslaunch','sa_livo','ncd_accuracy.launch','params:='+str(folder/'launch.yaml'),'output:='+str(folder)]
    effective=baseline.verified_params(cmd,expected,set())
    paths=[BIN/'fastlivo_mapping',ROOT/'devel/lib/liblaser_mapping.so',ROOT/'devel/lib/libloop_closure.so',
           PACKAGE/'launch/ncd_accuracy.launch',PACKAGE/'src/mapper/LIVMapper.cpp',PACKAGE/'src/loop/loop_closure.cpp',Path(__file__)]
    receipt.update(params=effective,command=cmd,bag_sha256=input_digest,origin_bag_sha256=m['files'][m['sequences'][sequence]['bag']],
                   software={str(p):c.sha(p) for p in paths})
    c.write_json(folder/'replay.json',receipt)
    with (folder/'launch.log').open('w') as log:
        proc=subprocess.run(cmd,env=baseline.sensor_env(),stdout=log,stderr=subprocess.STDOUT)
    log=(folder/'launch.log').read_text(errors='replace')
    if proc.returncode or '[ DIRECT BAG ] finished:' not in log or 'process has finished cleanly' not in log:
        raise ValueError('incomplete replay: '+str(folder))
    if case!='lio': receipt['camera']=check_camera(folder/'camera.csv',switch['time_offset/img_time_offset'])
    if graph:
        backend=c.read_json(folder/'backend_summary.json')
        if not backend['finished'] or backend['skipped_frames']:raise ValueError('incomplete graph')
        receipt['map']=c.map_identity(folder/'optimized_map.pcd',ident['calibration'])
    files=[p for p in folder.rglob('*') if p.is_file() and p.name!='replay.json']
    receipt.update(complete=True,files={str(p.relative_to(folder)):c.sha(p) for p in files})
    c.write_json(folder/'replay.json',receipt)
    print(case,folder,flush=True)
    return folder


def stationary_controls(out):
    import rosbag
    from score_accuracy_ncd import gravity_input
    m=baseline.load_manifest(Path(read_protocol(out)['run']))
    bag=Path(m['sequences']['easy']['bag'])
    if c.sha(bag)!=m['files'][str(bag)]:raise ValueError('changed initialization source')
    times,imu=gravity_input(m)
    partition=attempt_dir(out,'stationary-set')
    selected=None
    for i,t in enumerate(times):
        end=np.searchsorted(times,t+c.NS)
        if end<len(times) and stationary_prefix(times[i:end+1],imu[i:end+1])['eligible']:
            selected=int(t)
            break
    result=dict(protocol=c.sha(out/'protocol.json'),source_sha256=c.sha(bag),start_ns=selected,
                complete=False,captures={})
    c.write_json(partition/'stationary.json',result)
    if selected is None:
        result.update(complete=True,reason='no continuous stationary IMU window')
    else:
        # All three variants use exactly the same messages, header times and original record order.
        path=partition/'easy-common-start.bag'
        topics=[m['profile'][k] for k in ('imu','image','lidar')]
        with rosbag.Bag(str(bag)) as original,rosbag.Bag(str(path),'w') as clipped:
            for topic,msg,stamp in original.read_messages(topics=topics):
                if msg.header.stamp.to_nsec()>=selected:clipped.write(topic,msg,stamp)
        result['bag_sha256']=c.sha(path)
        for case in ('base','shift','stationary'):
            capture=replay(out,case,partition=partition,source=path)
            result['captures'][case]=[capture.name,c.sha(capture/'replay.json')]
        result['complete']=True
    c.write_json(partition/'stationary.json',result)
    print(partition,flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='stage',required=True)
    p=sub.add_parser('prepare')
    for name in ('run','study','official'):p.add_argument('--'+name,type=Path,required=True)
    q=sub.add_parser('replay')
    q.add_argument('cases',nargs='+',choices=CASES)
    controls=sub.add_parser('stationary-controls')
    for stage in (p,q,controls):stage.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    out=args.output.resolve()
    if args.stage=='prepare':init(out,args.run.resolve(),args.study.resolve(),args.official.resolve())
    elif args.stage=='stationary-controls':stationary_controls(out)
    else:
        for case in args.cases: replay(out,case)


if __name__=='__main__':
    main()
