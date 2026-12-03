"""Measure held-out vertical error and gravity-direction information from NCD replays."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import accuracy_ncd as accuracy
import evaluate_ncd as baseline
import ncd_common as c
import score_accuracy_ncd as scorer

# First two intervals are diagnostic. The others are disjoint comparison intervals.
SEGMENTS = ((112,118),(176,180),(126,132),(148,152))


def increment_errors(times, arc, reference_z, estimated_z, distances=(1,5,10)):
    times, arc = np.asarray(times), np.asarray(arc)
    if len(times) != len(arc) or np.any(np.diff(times)<=0) or np.any(np.diff(arc)<0):
        raise ValueError('invalid ordered trajectory')
    breaks = np.r_[0, np.cumsum(np.diff(times)>c.MAX_GAP)]
    residual = np.asarray(estimated_z)-np.asarray(reference_z)
    out = {}
    for distance in distances:
        ends = np.searchsorted(arc, arc+distance)
        starts = np.flatnonzero(ends<len(times))
        ends = ends[starts]
        valid = (breaks[ends]==breaks[starts]) & np.isfinite(residual[starts]) & np.isfinite(residual[ends])
        delta = residual[ends[valid]]-residual[starts[valid]]
        out[distance] = dict(windows=len(delta), missing=int((~valid).sum()),
                             short_tail=int(len(times)-len(starts)),
                             signed_median_m=float(np.median(delta)) if len(delta) else None,
                             p95_m=float(np.percentile(abs(delta),95)) if len(delta) else None)
    return out


def vertical_information(matrix, gravity):
    h = np.asarray(matrix)
    g = np.asarray(gravity,dtype=float)
    if not np.all(np.isfinite(h)) or not np.all(np.isfinite(g)) or np.linalg.norm(g)<1e-9:
        raise ValueError('invalid information or gravity')
    v = np.r_[np.zeros(3),g/np.linalg.norm(g)]
    _, _, basis = np.linalg.svd(v[None,:], full_matrices=True)
    free = basis[1:].T
    cross = free.T @ h @ v
    return max(0.,float(v@h@v - cross @ np.linalg.pinv(free.T@h@free,rcond=1e-10) @ cross))


def pitch_vertical_coupling(h, gravity, rotation):
    up=-gravity/np.linalg.norm(gravity)
    lateral=rotation[:,1]-up*(rotation[:,1]@up)
    if np.linalg.norm(lateral)<1e-8:return None
    pitch=np.r_[lateral/np.linalg.norm(lateral),np.zeros(3)]
    vertical=np.r_[np.zeros(3),up]
    product=(pitch@h@pitch)*(vertical@h@vertical)
    return float(pitch@h@vertical/np.sqrt(product)) if product>0 else None


def numbers(row, keys):
    try:
        values=np.array([float(row[k]) for k in keys])
    except (KeyError,ValueError,TypeError):
        return None
    return values if np.all(np.isfinite(values)) else None


def front_end_support(path, origin, trajectory):
    with path.open() as stream:
        observations=list(csv.DictReader(stream))
    result=[]
    bins=('wall','oblique','horizontal')
    information=['info%d%d'%(i,j) for i in range(6) for j in range(6)]
    scaling=np.diag([.5,.5,.5,1.,1.,1.])  # Use the 2 m rotation scale of the production quality output.
    for lo,hi in SEGMENTS:
        samples=[r for r in observations if lo<=float(r['stamp'])-origin<hi]
        totals, fractions, signed_counts, signed = [], [], [], []
        supports, ranks, weak_vertical, pitch_couplings = [], [], [], []
        turn, plane_error = [], []
        for r in samples:
            counts=numbers(r,bins)
            if counts is not None and np.all(counts>=0):
                totals.append(int(counts.sum()))
                if counts.sum()>0:fractions.append(counts)
            else:
                counts=None
                count=numbers(r,['matches'])
                if count is not None and count[0]>=0:totals.append(int(count[0]))
            sums=numbers(r,[k+'_signed_sum' for k in bins])
            if counts is not None and counts.sum()>0 and sums is not None:
                signed.append(sums)
                signed_counts.append(counts)
            g=numbers(r,['gx','gy','gz'])
            if g is None or np.linalg.norm(g)<1e-8:continue
            stamp=c.ns(r['stamp'])
            now=trajectory.at(stamp)
            flat=numbers(r,information)
            if flat is not None:
                h=flat.reshape(6,6)
                supports.append(vertical_information(h,g))
                eigen, axes=np.linalg.eigh(scaling@h@scaling)
                ranks.append(int(np.count_nonzero(eigen>max(0.,eigen[-1])*1e-6)))
                weak_vertical.append(float(abs(axes[3:,0]@(g/np.linalg.norm(g)))))
                if now is not None:
                    coupling=pitch_vertical_coupling(h,g,now[:3,:3])
                    if coupling is not None:pitch_couplings.append(coupling)
            if now is not None and sums is not None and counts is not None and counts[2]>0:
                before=trajectory.at(stamp-50000000)
                if before is not None:
                    omega=Rotation.from_matrix(now[:3,:3]@before[:3,:3].T).as_rotvec()/.05
                    turn.append(float(omega@(g/np.linalg.norm(g))))
                    plane_error.append(sums[2]/counts[2])
        counts=np.sum(fractions,axis=0) if fractions else None
        row=dict(interval_s=[lo,hi],frames=len(samples),usable_frames=len(totals),
                 matches_median=float(np.median(totals)) if totals else None,
                 normal_fraction=(counts/counts.sum()).tolist() if fractions else None,
                 vertical_information_median=float(np.median(supports)) if supports else None,
                 scaled_rank_median=float(np.median(ranks)) if ranks else None,
                 weakest_axis_vertical_median=float(np.median(weak_vertical)) if weak_vertical else None,
                 signed_residual_m=None)
        if signed:
            row['signed_residual_m']=[float(s/n) if n else None for s,n in
                                      zip(np.sum(signed,axis=0),np.sum(signed_counts,axis=0))]
        if len(turn)>2 and np.std(turn)>0 and np.std(plane_error)>0:
            row['yaw_rate_vs_signed_horizontal_residual_r']=float(np.corrcoef(turn,plane_error)[0,1])
        row['pitch_vertical_normalized_cross']=dict(samples=len(pitch_couplings),
            signed_median=float(np.median(pitch_couplings)) if pitch_couplings else None,
            abs_median=float(np.median(np.abs(pitch_couplings))) if pitch_couplings else None)
        row['available_frames']=dict(matches=len(totals),normals=len(fractions),signed_residuals=len(signed),
                                     gravity_and_information=len(supports),pitch_coupling=len(pitch_couplings))
        row['missing_reason']={k:'no usable observations in interval' for k,v in row['available_frames'].items() if v==0}
        result.append(row)
    return result


def height_metrics(comparison,source,truth,split):
    held=np.asarray([t for t in comparison['common_ns'] if t>=split],dtype=np.int64)
    variant=comparison['variants'].get('shift')
    if variant is None or not len(held):
        empty=np.array([])
        return dict(heldout_samples=len(held),holdout=None,end_minus_start_m=None,
                    increments=increment_errors(empty,empty,empty,empty),
                    segment_increments=[],independent_segments_with_windows={d:0 for d in (1,5,10)},
                    reason=comparison.get('reason','no supported holdout')),held[:0],empty
    transform=np.asarray(variant['T_world_map'])
    reference=np.array([truth.at(t)[:3,3] for t in held])
    estimated=np.array([(transform@source.at(t))[:3,3] for t in held])
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(reference,axis=0),axis=1))]
    error=estimated[:,2]-reference[:,2]
    seconds=(held-source.times[0])/c.NS
    segments=[]
    for lo,hi in SEGMENTS:
        mask=(seconds>=lo)&(seconds<hi)
        segments.append(dict(interval_s=[lo,hi],samples=int(mask.sum()),
            increments=increment_errors(held[mask],arc[mask],reference[mask,2],estimated[mask,2])))
    return dict(heldout_samples=len(held),holdout=variant['holdout'],
                end_minus_start_m=float(error[-1]-error[0]),
                segment_increments=segments,independent_segments_with_windows={
                    d:sum(v['increments'][d]['windows']>0 for v in segments) for d in (1,5,10)},
                increments=increment_errors(held,arc,reference[:,2],estimated[:,2])),held,error


def motion_strata(times,reference,estimated):
    # Use the preceding second of GT only for post-run stratification.
    groups={key:[] for key in ('level','turn','grade')}
    times=np.asarray(times)
    for i,t in enumerate(times):
        j=np.searchsorted(times,t-c.NS,side='right')-1
        if j<0 or t-times[j]>1.1*c.NS: continue
        delta=reference[i,:3,3]-reference[j,:3,3]
        angle=np.degrees(Rotation.from_matrix(reference[j,:3,:3].T@reference[i,:3,:3]).magnitude())
        if angle>=10: key='turn'
        elif abs(delta[2])>=.05*max(.5,np.linalg.norm(delta[:2])): key='grade'
        else: key='level'
        groups[key].append(i)
    result={}
    for key,ids in groups.items():
        out=dict(samples=len(ids),signed_z_median=None,abs_z_p95=None,xy_p95=None,
                 rotation_p95=None,nonoverlapping_windows=0,axis_median_m=None,axis_abs_p95_m=None,
                 independent_window_ends_ns=[],independent_axis_abs_p95_m=None)
        if ids:
            error=estimated[ids,:3,3]-reference[ids,:3,3]
            angles=Rotation.from_matrix(reference[ids,:3,:3].transpose(0,2,1)@estimated[ids,:3,:3]).magnitude()
            last=None;independent=[]
            for local,i in enumerate(ids):
                if last is None or times[i]-last>=c.NS:
                    independent.append(local);last=times[i]
                    out['independent_window_ends_ns'].append(int(last))
            out['nonoverlapping_windows']=len(independent)
            out.update(axis_median_m=np.median(error,axis=0).tolist(),
                       axis_abs_p95_m=np.percentile(abs(error),95,axis=0).tolist(),
                       independent_axis_abs_p95_m=np.percentile(abs(error[independent]),95,axis=0).tolist(),
                       signed_z_median=float(np.median(error[:,2])),
                       abs_z_p95=float(np.percentile(abs(error[:,2]),95)),
                       xy_p95=float(np.percentile(np.linalg.norm(error[:,:2],axis=1),95)),
                       rotation_p95=float(np.percentile(np.degrees(angles),95)))
        result[key]=out
    return result


def scan_clock_evidence(manifest):
    import rosbag
    from itertools import islice
    rows=[]
    with rosbag.Bag(manifest['sequences']['easy']['bag']) as bag:
        for _,msg,_ in islice(bag.read_messages(topics=[manifest['profile']['lidar']]),40):
            field=next((f for f in msg.fields if f.name=='t'),None)
            if field is None or field.datatype!=6 or field.count!=1:
                return dict(reason='no uint32 t field',scans=rows)
            values=np.ndarray((msg.height,msg.width),dtype='>u4' if msg.is_bigendian else '<u4',
                              buffer=msg.data,offset=field.offset,strides=(msg.row_step,msg.point_step))
            rows.append([msg.header.stamp.to_nsec(),int(values.min()),int(values.max())])
    if len(rows)<2:return dict(scans=rows,reason='insufficient scan clock coverage')
    periods=np.diff(np.array(rows)[:,0]);span=np.array([hi-lo for _,lo,hi in rows[:-1]])
    return dict(scans=rows,input_unit='nanoseconds',frontend_curvature='milliseconds',
                period_median_ns=float(np.median(periods)),point_span_median_ns=float(np.median(span)),
                span_over_period_median=float(np.median(span/periods)),
                independent_firing_time_reference=None)


def attribution(study,manifest,source,truth,comparison,held):
    transform=np.asarray(comparison['variants']['shift']['T_world_map'])
    ref=np.array([truth.at(t) for t in held])
    poses=np.array([transform@source.at(t) for t in held])
    gravity_path=study/'gravity-observations.json'
    gravity=c.read_json(gravity_path)
    original=c.read_json(study/'scored/report.json')
    clock=scan_clock_evidence(manifest)
    nominal=c.rigid(manifest['T_base_imu'])
    no_arm=nominal.copy();no_arm[:3,3]=0
    control=c.read_gt(manifest['sequences']['easy']['gt'],no_arm)
    alt=scorer.paired_report({'shift':source},control,np.asarray(comparison['common_ns']),manifest['split_ns'])
    return dict(strata=motion_strata(held,ref,poses),clock=clock,
                observation_sha=dict(gravity=c.sha(gravity_path),sealed_score=c.sha(study/'scored/report.json'),
                                     scan_bag=manifest['files'][manifest['sequences']['easy']['bag']]),
                coordinate_axes=['world_x','world_y','world_z'],
                factor_controls=dict(camera_shift=comparison['paired_differences']['base_to_shift'],
                zero_reference_lever_arm=dict(T_base_imu=no_arm.tolist(),
                     holdout=alt['variants']['shift']['holdout'],use='diagnostic reference only'),
                gravity=dict(eligible_imu_prefix=gravity['prefix'],stationary_windows=len(gravity['stationary_windows']),
                             gt_covers_initialization=gravity['gt_covers_init'],reference_proxy=gravity['reference']),
                installed_rig=dict(source=manifest['rig_source'],nominal=nominal.tolist(),
                                   direction='T_world_imu=T_world_base*T_base_imu')),
                independent_controls=dict(static_recording=None,extrinsic_survey=None,deskew_reference=None),
                causal_attribution=None,reason='no independent same-rig survey, firing clock or stationary recording supplied',
                original_medium_static=original['static']['original'])


def score(root, output, capture=None,diagnose=False):
    protocol=accuracy.read_protocol(root)
    manifest_path=Path(protocol['run'])/'manifest.json'
    if c.sha(manifest_path)!=protocol['dependencies'][str(manifest_path)]:raise ValueError('changed origin manifest')
    m=baseline.load_manifest(manifest_path.parent)
    truth=scorer.truth_for(m,'easy')
    base, _=scorer.sensor_capture(root,'base')
    shift, origin_receipt=scorer.sensor_capture(root,'shift')
    source=c.read_tum(shift/'raw_trajectory.tum')
    times=c.read_tum(base/'raw_trajectory.tum').times
    comparison=scorer.paired_report({'base':c.read_tum(base/'raw_trajectory.tum'),'shift':source},
                                    truth,times,m['split_ns'])
    result,held,error=height_metrics(comparison,source,truth,m['split_ns'])
    result['overlapping_windows']=True
    result['paired_grid']={k:comparison[k] for k in ('grid_count','missing','reference_missing','common_ns','usable','coverage')}
    if capture is not None:
        receipt=c.read_json(capture/'stage2_capture.json')
        if (not receipt['complete'] or receipt['case']!='shift' or receipt['sequence']!='easy'
                or receipt['source']!=c.sha(shift/'replay.json') or receipt['bag_sha256']!=origin_receipt['bag_sha256']
                or receipt['identity']!=origin_receipt['identity'] or not receipt['params']['/laserMapping/evaluation/record_constraint_support']
                or receipt['params']['/laserMapping/loop_closure/enabled']):
            raise ValueError('vertical support requires an independent loop-off replay')
        accuracy.compare_parameters(origin_receipt['params'],receipt['params'],('evaluation/output_dir','evaluation/record_constraint_support'))
        obs=scorer.checked(capture,receipt,'constraint_observations.csv')
        replay=c.read_tum(scorer.checked(capture,receipt,'raw_trajectory.tum'))
        paired=scorer.paired_report({'frozen':source,'repeat':replay},truth,times,m['split_ns'])
        result.update(replay_holdout={k:v['holdout'] for k,v in paired['variants'].items()},
                      replay_common=len([t for t in paired['common_ns'] if t>=m['split_ns']]),
                      support=front_end_support(obs,source.times[0]/c.NS,replay), capture_sha256=c.sha(capture/'stage2_capture.json'))
        for row in result['support']:
            lo,hi=row['interval_s']
            seconds=(held-source.times[0])/c.NS
            local=error[(seconds>=lo)&(seconds<hi)]
            row.update(holdout_samples=len(local), signed_z_median_m=float(np.median(local)) if len(local) else None,
                       abs_z_p95_m=float(np.percentile(abs(local),95)) if len(local) else None)
    else:
        result['support_reason']='original capture has no oriented normal residuals or full information matrix'
    c.new_dir(output)
    if diagnose: result['attribution']=attribution(root,m,source,truth,comparison,held)
    c.write_json(output/'height.json',result)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--replay',type=Path)
    parser.add_argument('--diagnose',action='store_true')
    args=parser.parse_args()
    score(args.study.resolve(),args.output.resolve(),args.replay,args.diagnose)
