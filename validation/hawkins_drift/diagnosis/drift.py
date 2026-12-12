#!/usr/bin/python3
"""Score only the local LiDAR motion between a frozen launch anchor and later scans."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'hawkins_v2'))
from run_degenerate import check_seal, digest, read, require, TRIALS
from score_degenerate import c, Reference, REFERENCE


def extrinsics(folder):
    params = read(folder/'params.json')
    T = np.eye(4)
    T[:3,:3] = np.reshape(params['/laserMapping/extrin_calib/extrinsic_R'], (3,3))
    T[:3,3] = params['/laserMapping/extrin_calib/extrinsic_T']
    return c.rigid(T)


def load(root):
    check_seal(root)
    result = read(root/'results.json')
    require(result['reference_sha256'] == digest(REFERENCE), 'reference drift')
    require(set(result['localization']['trials']) == set(TRIALS), 'incomplete trial set')
    truth = Reference(REFERENCE)
    all_rows = {}
    calibrations = {}
    for name in TRIALS:
        folder = root/'localization/C5/L6/localization'/name
        ext = extrinsics(folder)
        calibrations[name] = ext
        launches = {}
        with (folder/'verification.jsonl').open() as f:
            for line in f:
                event = json.loads(line)
                attempt = event['attempt']
                if event['event'] == 'launch':
                    require(attempt not in launches, 'duplicate launch')
                    launches[attempt] = event
                if event['event'] != 'compare':
                    continue
                launch = launches[attempt]
                require(all(launch[k] == event[k] for k in ('session','epoch','anchor_stamp')), 'query mismatch')
                anchor_ns = c.ns(launch['anchor_stamp'])
                stamp_ns = c.ns(event['stamp'])
                key = (name,anchor_ns,stamp_ns,event['scan_id'])
                require(key not in all_rows, 'duplicate comparison')
                first = truth.at(anchor_ns)
                last = truth.at(stamp_ns)
                require(first is not None and last is not None, 'missing reference')
                # Evaluate the motion of the sensor centre in the original sensor basis.
                gt = np.linalg.inv(first @ ext) @ (last @ ext)
                motion = event['relative']
                measured = c.pose(motion[:3], motion[3:])
                delta = measured[:3,3] - gt[:3,3]
                degrees = np.degrees(Rotation.from_matrix(measured[:3,:3] @ gt[:3,:3].T).as_rotvec())
                displacement = np.linalg.norm(gt[:3,3])
                all_rows[key] = dict(start=name, attempt=attempt, anchor_ns=anchor_ns, stamp_ns=stamp_ns,
                                    scan_id=event['scan_id'], elapsed_s=(stamp_ns-anchor_ns)/1.e9,
                                    nominee=event.get('nominee',event['winner']), distance_m=displacement,
                                    range_error_m=np.linalg.norm(measured[:3,3])-displacement,
                                    error_m=np.linalg.norm(delta), error_deg=np.linalg.norm(degrees),
                                    ref_x=gt[0,3], ref_y=gt[1,3], ref_z=gt[2,3],
                                    local_x=measured[0,3], local_y=measured[1,3], local_z=measured[2,3],
                                    dx_m=delta[0], dy_m=delta[1], dz_m=delta[2],
                                    rx_deg=degrees[0], ry_deg=degrees[1], rz_deg=degrees[2])
    return all_rows, calibrations


def summarize(rows):
    if not rows:
        return 'no common scans'
    data = np.array([[r[k] for k in ('error_m','error_deg','dx_m','dy_m','dz_m','rz_deg')] for r in rows])
    rms = np.sqrt(np.mean(data**2,axis=0))
    return 'n={} time={:.3f}-{:.3f} s rmse(m,deg,x,y,z,rz)={} p95(m)={:.3f}'.format(
        len(rows),rows[0]['elapsed_s'],rows[-1]['elapsed_s'],np.round(rms,4),np.percentile(data[:,0],95))


def report(root, rows):
    print('sealed batch',root)
    groups = defaultdict(list)
    for k in sorted(rows):
        sample = rows[k]
        groups[(sample['start'],sample['attempt'])].append(sample)
    for (start,attempt), samples in groups.items():
        print(start,'attempt',attempt,summarize(samples))
        first_nominee = next((r for r in samples if r['nominee'] >= 0), None)
        for label,r in [('first',samples[0]),('nominated',first_nominee),('last',samples[-1])]:
            if r is not None:
                print(' ',label,'t, m, deg, x, y, z, rz',np.round([r[k] for k in
                      ('elapsed_s','error_m','error_deg','dx_m','dy_m','dz_m','rz_deg')],4))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--baseline',type=Path)
    parser.add_argument('--csv',type=Path)
    args = parser.parse_args()
    data, cal = load(args.run.resolve())
    report(args.run,data)
    if args.csv and data:
        with args.csv.open('x',newline='') as f:
            writer = csv.DictWriter(f,fieldnames=list(next(iter(data.values()))))
            writer.writeheader()
            writer.writerows(data[k] for k in sorted(data))
    if args.baseline:
        base, prior = load(args.baseline.resolve())
        print('Prior batch', args.baseline)
        print('Matched on raw scan ID, processed timestamp, anchor timestamp, start and calibration.')
        for name in TRIALS:
            require(np.array_equal(cal[name],prior[name]), 'different calibration')
            keys = [k for k in sorted(data.keys() & base.keys()) if k[0] == name]
            print(name,'prior  ',summarize([base[k] for k in keys]))
            print(name,'current',summarize([data[k] for k in keys]))


if __name__ == '__main__':
    main()
