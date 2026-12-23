#!/usr/bin/python3
"""Re-score retained raw poses, synchronized slices and reference sensor counts."""
import argparse
from collections import Counter
import csv
import hashlib
from itertools import zip_longest
from pathlib import Path
import sys
import re
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

HERE=Path(__file__).resolve().parents[1]
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
import audit_sensor_input as audit
import compare_hilti_degeneracy as pauses
import evaluate_hilti_frontend as hilti
import ncd_common as c
import ncd_easy

PROV=HERE/'provenance'
OUTPUT=HERE/'analysis'
DATA=ROOT/'dataset'


def write_rows(path, keys, rows):
    with path.open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(keys)
        writer.writerows(rows)


def write_tum(path,times,poses):
    quats=Rotation.from_matrix(poses[:,:3,:3]).as_quat()
    with path.open('w') as f:
        for t,p,q in zip(times,poses,quats):
            f.write('%d.%09d '%divmod(int(t),c.NS)+' '.join('%.12f'%v for v in [*p[:3,3],*q])+'\n')


def check(value,message):
    if not value:
        raise ValueError(message)


def inspect_run(directory,group,dest):
    log=directory/'launch.log'
    params=yaml.safe_load((directory/'params.yaml').read_text())
    prefix='/laserMapping/'
    p={k[len(prefix):]:v for k,v in params.items() if k.startswith(prefix)}
    check(p['common/img_rate_hz']==0 and not p['loop_closure/enabled'] and p['common/img_en']
          and p['evaluation/record_observations'] and not p.get('saif/force_lio_only_en'),str(directory))
    directional=p['saif/observability_en']
    check(directional==(directory.name!='native'),'unexpected solver')
    robust=directory.name=='robust'
    check((p.get('saif/scan_recovery_min_gate',0)>0)==robust and
          (p.get('sa_vio/reference_age_s',0)>0)==robust and
          p.get('sa_vio/adaptive_noise_en',False)==robust,'wrong profile')
    reference=PROV/(group+'_input.json')
    raw=c.read_json(reference)
    for sensor,param in [('imu','imu_topic'),('lidar','lid_topic'),('camera','img_topic')]:
        check(raw['topics'][sensor]==p['common/'+param],'wrong sensor topic')
    receipt=audit.check(reference,log)
    receipt['reference']=str(reference.relative_to(HERE))
    check(receipt['native_input'] and receipt['all_camera_frames_queued'],'sensor header mismatch')
    track=c.read_tum(directory/'raw_trajectory.tum')
    if group=='hilti':
        hilti.audit(directory,track)
    text=log.read_text(errors='replace')
    check('process has finished cleanly' in text and 'DIRECT BAG ] finished:' in text,'incomplete run')
    if (directory/'exit_code.txt').exists():
        check(int((directory/'exit_code.txt').read_text())==0,'nonzero exit code')
    digest=hashlib.sha256()
    counts=Counter()
    samples=[]
    headers=[]
    with (directory/'observations.csv').open() as f,(directory/'livo_quality.csv').open() as h:
        for t,row,q in zip_longest(track.times,csv.DictReader(f),csv.DictReader(h)):
            check(t is not None and row and q and abs(t-int(row['stamp_ns']))<=1000,'timestamp mismatch')
            ok=row['admitted']=='1'
            check(q['finite']=='1' and q['map_blocked']==str(int(not ok)),'state or admission mismatch')
            if ok and directional:
                check(row['solved']=='1' and int(row['plane_supports'])>=6 and int(row['rank'])>=3 and
                      int(row['observable_rank'])==6,'insufficient directional support')
            counts[row['reason']]+=1
            digest.update((','.join(row[k] for k in hilti.INPUT_FIELDS)+'\n').encode())
            speed=np.linalg.norm([float(row[k]) for k in ('vx','vy','vz')])
            headers.append(int(row['header_ns']))
            samples.append((ok,float(row['visual_q']),float(q['frontend_ms']),speed,int(q['matches'])))
    arr=np.array(samples)
    check(np.isfinite(arr).all() and arr[:,2].min()>=0 and arr[:,1].min()>=0 and arr[:,1].max()<=1,'invalid quality')
    accepted=arr[:,0].astype(bool)
    with (directory/'rejected_observations.csv').open() as f:
        rejected=Counter()
        for row in csv.DictReader(f):
            rejected[row['reason']]+=1
            headers.append(int(row['header_ns']))
    windows=list(pauses.pauses(track.times,accepted))
    write_rows(dest/'pauses.csv',['first_blocked_ns','last_blocked_ns','slices','elapsed_ms'],
               [(track.times[s.start],track.times[s.stop-1],s.stop-s.start,dt/1e6) for dt,s in windows])
    total=raw['streams']['camera']['count']
    missing=total-len(headers)
    # Rebuild the exact bag sequence from committed and rejected camera events.
    # Only a contiguous suffix is allowed to remain without an event.
    check(0<=missing<=len(raw['camera_tail_ns']),'too many unaccounted camera frames')
    tail=raw['camera_tail_ns'][-missing:] if missing else []
    stream=audit.empty_sequence()
    for stamp in sorted(headers)+tail:
        audit.observe(stream,stamp)
    check(all(stream[k]==raw['streams']['camera'][k] for k in audit.FIELDS),'camera sequence holes')
    receipt['verified_unsolved_tail_ns']=tail
    receipt['camera_event_hash_verified']=True
    receipt.update(initialization_and_rejections=dict(rejected),map_reasons=dict(counts),
                   camera_headers_without_observation_row=total-len(arr)-sum(rejected.values()),
                   synchronized_slice_sha256=digest.hexdigest())
    c.write_json(dest/'input_audit.json',receipt)
    stats=dict(group=group,mode=directory.name,camera_count=total,poses=len(arr),slices_sha256=digest.hexdigest(),
               max_pose_gap_ms=float(np.max(np.diff(track.times))/1e6),
               peak_speed_m_s=float(arr[:,3].max()),admitted=int(accepted.sum()),
               longest_pause_s=float(max((w[0] for w in windows),default=0)/c.NS),
               q_zero=int((arr[:,1]==0).sum()),matches_median=float(np.median(arr[:,4])),
               guard_active_rows=len(re.findall(r'\[ SA-GUARD \][^\n]*active=1',text)),
               explicit_recoveries=text.count('[ SA-RECOVERY ]'),
               tracking_established=text.count('[ SA-VIO ] tracking established'),
               frontend_mean_ms=float(np.mean(arr[:,2])),
               over_camera_period=int((arr[:,2]>1000/raw['streams']['camera']['mean_hz']).sum()))
    for percentile in [50,95,99]:
        stats['frontend_p%d_ms'%percentile]=float(np.percentile(arr[:,2],percentile))
    return track,stats,p


def errors(gt,est):
    delta=np.linalg.inv(gt)@est
    return np.column_stack([100*np.linalg.norm(delta[:,:3,3],axis=1),
                            np.degrees(Rotation.from_matrix(delta[:,:3,:3]).magnitude())])


def stats_for(err,prefix='',full=False):
    stats={}
    for axis,col in enumerate(['pos_cm','rot_deg']):
        x=err[:,axis]
        stats[prefix+'rmse_'+col]=float(np.sqrt(np.mean(x*x)))
        stats[prefix+'p95_'+col]=float(np.percentile(x,95))
        if full:
            stats[prefix+'median_'+col]=float(np.median(x))
            stats[prefix+'max_'+col]=float(np.max(x))
    return stats


def relative_pairs(times):
    # Nearest measured pose to 1 s later, within 50 ms and without crossing an outage.
    ends=np.clip(np.searchsorted(times,times+c.NS),1,len(times)-1)
    ends-=np.abs(times[ends]-times-c.NS)>np.abs(times[ends-1]-times-c.NS)
    blocks=np.cumsum(np.r_[False,np.diff(times)>c.MAX_GAP])
    valid=(np.abs(times[ends]-times-c.NS)<=50_000_000)&(blocks[ends]==blocks)
    return np.flatnonzero(valid),ends[valid]


def score_group(group,modes):
    out=OUTPUT/group
    out.mkdir(exist_ok=True)
    if group=='hilti':
        truth=c.read_tum(hilti.TRUTH)
        target=hilti.anchors(truth,None)
        split=None
    else:
        seq=group.split('_')[0]
        transform=c.base_imu(PROV/'halo.urdf.xacro')
        truth=target=c.read_gt(DATA/'ground_truth'/('gt-nc-quad-'+seq+'.csv'),transform)
        split=ncd_easy.lap_boundary(truth)
        c.write_json(out/'T_base_imu.json',transform.tolist())
    write_tum(out/'ground_truth_imu.tum',truth.times,truth.poses)
    runs=[]
    mask=np.ones(len(target.times),dtype=bool)
    for mode in modes:
        d=HERE/'runs'/group/mode
        dest=out/mode
        dest.mkdir(exist_ok=True)
        track,stats,p=inspect_run(d,group,dest)
        check(stats['max_pose_gap_ms']<=200,'pose gap above 200 ms')
        if split is not None:
            coverage=ncd_easy.coverage(track,truth,split)
            c.write_json(dest/'coverage.json',coverage)
            check(coverage['ok'],'incomplete NCD coverage')
        available=(target.times>=track.times[0])&(target.times<=track.times[-1])
        mask &= available
        stats['gt_not_covered_at_start']=int((truth.times<track.times[0]).sum())
        stats['gt_not_covered_at_end']=int((truth.times>track.times[-1]).sum())
        stats['uncovered_end_s']=max(0,int(track.times[-1])-int(truth.times[-1]))/c.NS
        runs.append((dest,track,stats,p))
    check(len({r[2]['slices_sha256'] for r in runs})==1,'different sensor slices within '+group)
    if len(runs)>=2:
        base=runs[-2][-1]
        new=runs[-1][-1]
        changed={k:[base.get(k),new.get(k)] for k in sorted(set(new)|set(base)) if base.get(k)!=new.get(k)}
        c.write_json(out/'param_changes.json',changed)
        check(not set(changed)-{'saif/scan_recovery_min_gate','sa_vio/adaptive_noise_en',
              'sa_vio/reference_age_s','sa_vio/adaptive_noise_min_sigma','evaluation/output_dir','evo/seq_name'},
              'unexpected differences in controlled pair')
    ts=target.times[mask]
    gt=target.poses[mask]
    check(len(ts)>=.98*len(target.times),'insufficient GT')
    write_rows(out/'excluded_gt.csv',['stamp_ns','reason'],[
        (int(t),'outside_fixed_window' if t<target.times[0] or t>target.times[-1] else 'outside_shared_coverage')
        for t in np.setdiff1d(truth.times,ts)])
    left,right=relative_pairs(ts)
    motion=np.linalg.inv(gt[left])@gt[right]
    for dest,track,stats,p in runs:
        poses=np.stack([track.at(t) for t in ts])
        T=c.fit_rigid(poses[:,:3,3],gt[:,:3,3])
        aligned=T@poses
        err=errors(gt,aligned)
        stats.update(gt_total=len(truth.times),gt_used=len(ts),rpe_pairs=len(left))
        stats.update(stats_for(err,full=True))
        write_tum(dest/'aligned_trajectory.tum',track.times,T@track.poses)
        c.write_json(dest/'alignment.json',T.tolist())
        write_rows(dest/'errors.csv','stamp_ns,t_s,gt_x,gt_y,gt_z,est_x,est_y,est_z,pos_cm,rot_deg'.split(','),
                   [(int(t),(t-ts[0])/c.NS,*g[:3,3],*a[:3,3],*e) for t,g,a,e in zip(ts,gt,aligned,err)])
        rpe=errors(motion,np.linalg.inv(poses[left])@poses[right])
        stats.update(stats_for(rpe,'rpe1s_'))
        write_rows(dest/'rpe1s.csv',['from_ns','to_ns','pos_cm','rot_deg'],
                   [(int(ts[i]),int(ts[j]),*e) for i,j,e in zip(left,right,rpe)])
        if split is not None:
            first=ts<split
            fit=c.fit_rigid(poses[first,:3,3],gt[first,:3,3])
            second=errors(gt[~first],fit@poses[~first])
            stats.update(stats_for(second,'lap2_'))
            c.write_json(dest/'lap1_alignment.json',dict(split_ns=split,transform=fit.tolist(),
                                                        first=int(first.sum()),second=int((~first).sum())))
            write_rows(dest/'lap2_errors.csv',['stamp_ns','pos_cm','rot_deg'],
                       [(int(t),*e) for t,e in zip(ts[~first],second)])
        c.write_json(dest/'metrics.json',stats)
        print(group,stats['mode'],len(ts),'RMSE cm/deg',round(stats['rmse_pos_cm'],4),round(stats['rmse_rot_deg'],4),
              '1s cm/deg',round(stats['rpe1s_rmse_pos_cm'],4),round(stats['rpe1s_rmse_rot_deg'],4),flush=True)
    return [r[2] for r in runs]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('groups',nargs='*',help='default: all available groups')
    args=parser.parse_args()
    summary=[]
    groups=args.groups or sorted(d.name for d in (HERE/'runs').iterdir() if d.is_dir())
    for name in groups:
        modes=['recommended','robust'] if name=='hilti' else ['native','directional','robust']
        summary.extend(score_group(name,modes))
    if not args.groups:
        keys=list(dict.fromkeys(k for row in summary for k in row))
        write_rows(OUTPUT/'summary.csv',keys,[[row.get(k) for k in keys] for row in summary])
        c.write_json(OUTPUT/'summary.json',summary)
if __name__=='__main__':
    main()
