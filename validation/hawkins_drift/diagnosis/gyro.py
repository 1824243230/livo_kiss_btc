"""Read-only raw gyro versus stored local orientation comparison. No truth input."""

import argparse
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.interpolate import interp1d
from scipy.spatial.transform import Rotation


INPUT = Path(__file__).resolve().parents[2] / 'hawkins_v2' / 'input'


def integrate(stamps, rates, start, ends):
    knots = np.unique(np.r_[stamps[(stamps>start)&(stamps<ends[-1])],start,ends])
    gyro = interp1d(stamps,rates,axis=0)(knots)
    angular = (gyro[:-1]+gyro[1:])*.5*np.diff(knots)[:,None]
    rotations = [Rotation.identity()]
    for delta in Rotation.from_rotvec(angular):
        rotations.append(rotations[-1]*delta)
    return Rotation.from_quat([rotations[i].as_quat() for i in np.searchsorted(knots,ends)])


def compare(folder):
    cfg = json.loads((folder/'params.json').read_text())
    extrinsic = np.reshape(cfg['/laserMapping/extrin_calib/extrinsic_R'],(3,3))
    timestamps, raw = [], []
    with rosbag.Bag(str(INPUT/(folder.name+'.bag'))) as bag:
        for _,msg,_ in bag.read_messages(topics=['/imu/data']):
            timestamps.append(msg.header.stamp.to_sec())
            g = msg.angular_velocity
            raw.append(extrinsic.T @ np.array([g.x,g.y,g.z]))
    with (folder/'verification.jsonl').open() as f:
        rows = [json.loads(line) for line in f if '"event":"compare"' in line]
    for attempt in sorted(set(j['attempt'] for j in rows)):
        print(folder.name,attempt,'time, gyro discrepancy xyz, degrees, scan motion difference xyz')
        selected = [j for j in rows if j['attempt']==attempt]
        start = selected[0]['anchor_stamp']
        ends = np.array([j['stamp'] for j in selected])
        inertial = integrate(np.array(timestamps),np.array(raw),start,ends)
        estimated = Rotation.from_quat([j['relative'][3:] for j in selected])
        diff = np.degrees((estimated*inertial.inv()).as_rotvec())
        if len(ends)>1:
            increment = inertial[:-1].inv() * inertial[1:]
            scan_inc = estimated[:-1].inv() * estimated[1:]
            err = np.degrees((increment.inv()*scan_inc).as_rotvec())
            print('mean absolute change per scan',np.round(np.abs(err).mean(axis=0),4),
                  'p95 per scan',np.round(np.quantile(np.abs(err),.95,axis=0),4))
        for j in np.unique(np.r_[np.arange(0,len(ends),10),len(ends)-1]):
            print(*np.round(np.r_[ends[j]-start,diff[j],np.zeros(3) if j==0 else err[j-1]],3))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    base = parser.parse_args().run / 'localization/C5/L6/localization'
    for folder in sorted(base.iterdir()):
        compare(folder)
