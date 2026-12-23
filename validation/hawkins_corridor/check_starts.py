#!/usr/bin/python3
"""Preselect Hawkins return-leg starts from sensor headers and GT, without localization outputs."""
from pathlib import Path
import csv
import json

import numpy as np
import rosbag
import rospy
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
REF = ROOT / 'bag/SubT_MRS_Hawkins_Long_Corridor_RC/ground_truth_path.csv'
NS = 10**9
RETURN = 134
FOLLOW = 36


def intervals(rows):
    result = []
    for row in rows:
        if not result or row['start_s'] > result[-1]['end_s']:
            result.append(dict(start_s=row['start_s'], end_s=row['end_s'], windows=1))
        else:
            result[-1]['end_s'] = row['end_s']
            result[-1]['windows'] += 1
    return result


def main():
    cfg = yaml.safe_load((ROOT/'src/yh_livo/config/localization.yaml').read_text())['localization']
    with REF.open() as f:
        data = list(csv.reader(f))[1:]
    t0 = int(data[0][0])
    gt = np.array([int(r[0])-t0 for r in data])/NS
    values = np.array([r[1:] for r in data], float)
    xyz, quat = values[:, :3], values[:, 3:]
    poses = Slerp(gt, Rotation.from_quat(quat))
    turn = np.argmax(np.linalg.norm(xyz-xyz[0],axis=1))
    map_path = cKDTree(xyz[:turn])
    bag_path = HERE/'input/decoded.bag'
    if not bag_path.exists():
        bag_path = HERE/'input/livo.bag'  # IMU and LiDAR headers are unchanged by rectification
    imu, scans = [], []
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, rec in bag.read_messages(topics=['/imu/data','/velodyne_points'],
                                                 start_time=rospy.Time.from_sec(t0/NS+RETURN-.01)):
            stamp = msg.header.stamp.to_nsec()
            assert stamp == rec.to_nsec()
            if topic == '/imu/data':
                a, w = msg.linear_acceleration, msg.angular_velocity
                imu.append(((stamp-t0)/NS, w.x, w.y, w.z, a.x, a.y, a.z))
            else:
                field = next(f for f in msg.fields if f.name=='time')
                assert field.datatype == field.FLOAT32 and not msg.is_bigendian and msg.height==1
                offsets = np.ndarray((msg.width,), '<f4', msg.data, field.offset, (msg.point_step,))
                scans.append((stamp-t0, round(float(offsets.max())*NS)))
    imu = np.asarray(imu)
    ts = imu[:, 0]
    headers = np.array([x[0] for x in scans], dtype=np.int64)
    ends = np.array([sum(x) for x in scans])/NS
    assert np.isfinite(imu).all() and np.all(np.diff(ts)>0) and np.all(np.diff(ends)>0)
    stop = min(ts[-1], ends[-1], gt[-1])
    windows = []
    for i,h in enumerate(headers):
        t = h/NS
        j = np.searchsorted(ends, ends[i]+cfg['stationary_seconds'])
        if t<RETURN or j>=len(ends) or ends[j]>stop:
            continue
        end = ends[j]
        if j+1-i<cfg['stationary_frames'] or np.diff(ends[i:j+1]).max()>.2:
            continue
        sample = np.unique(np.r_[t,gt[(t<gt)&(gt<end)],ends[i:j+1]])
        pos = np.stack([np.interp(sample,gt,c) for c in xyz.T], axis=1)
        rots = poses(sample)
        d = np.linalg.norm(pos-pos[0],axis=1).max()
        angle = np.rad2deg((rots[0].inv()*rots).magnitude()).max()
        lo,hi = np.searchsorted(ts,[t,end])
        part = imu[lo:hi]
        if len(part)<180*(end-t) or np.diff(part[:,0]).max()>.05:
            continue
        gyro = np.linalg.norm(part[:,1:4].mean(0))
        gstd = np.linalg.norm(part[:,1:4].std(0))
        astd = np.linalg.norm(part[:,4:7].std(0))
        dist = map_path.query(pos)[0].max()
        windows.append(dict(start_s=t,end_s=end,start_ns=int(h)+t0,followup_s=stop-t,
                            scan_count=int(j+1-i),imu_count=int(hi-lo),max_position_delta_m=d,
                            max_rotation_delta_deg=angle,max_distance_to_outbound_m=dist,
                            mean_gyro_norm=gyro,gyro_std=gstd,acc_std=astd,
                            gt_ok=bool(d<=cfg['stationary_translation'] and angle<=cfg['stationary_rotation_deg']),
                            imu_ok=bool(gyro<=cfg['gyro_max'] and gstd<=cfg['gyro_std_max'] and astd<=cfg['acc_std_max'])))
    gt_good = [r for r in windows if r['gt_ok']]
    imu_good = [r for r in windows if r['imu_ok']]
    both = [r for r in gt_good if r['imu_ok']]
    eligible = [r for r in both if r['followup_s']>=FOLLOW and r['max_distance_to_outbound_m']<=8.]
    starts = [dict(id=f'static_{k}',**next(r for r in eligible if r['start_s']==s['start_s']))
              for k,s in enumerate(intervals(eligible))]
    gt_intervals = intervals(gt_good)
    for segment in gt_intervals:
        group = [r for r in gt_good if segment['start_s']<=r['start_s']<=segment['end_s']]
        segment['min_gyro_std'] = min(r['gyro_std'] for r in group)
        segment['min_acc_std'] = min(r['acc_std'] for r in group)
        segment['imu_ok_windows'] = sum(r['imu_ok'] for r in group)
        segment['followup_ok_windows'] = sum(int(r['followup_s']>=FOLLOW) for r in group)
    result = dict(gt_origin_ns=t0,turn_s=gt[turn],return_start_s=RETURN,min_followup_s=FOLLOW,
        time_basis='Seconds relative to the first GT timestamp. Start is the first scan header.',
        method=('Use full windows from the first scan header to the scan end at least 1 s after '
                'the first scan end. GT positions use linear interpolation and rotations SLERP at '
                'all GT samples and scan ends. Use vector standard deviations of all IMU samples. '
                'Require >=180 IMU/s, max IMU gap 50 ms and max scan gap 200 ms. '
                'Eligible starts stay within 8 m of outbound GT before the turn. Merge overlapping '
                'windows and take the earliest start in each. No scan registration performed.'),
        thresholds={k:cfg[k] for k in ('stationary_seconds','stationary_frames','stationary_translation',
                  'stationary_rotation_deg','gyro_max','gyro_std_max','acc_std_max')},
        windows_checked=len(windows),gt_intervals=gt_intervals,imu_intervals=intervals(imu_good),
        joint_intervals=intervals(both),eligible_windows=len(eligible),starts=starts,
        enough_for_three_starts=len(starts)>=3)
    out = json.dumps(result,indent=2,allow_nan=False)
    (HERE/'starts.json').write_text(out+'\n')
    print(out)


if __name__=='__main__':
    main()
