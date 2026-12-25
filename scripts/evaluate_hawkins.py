#!/usr/bin/env python3
"""Score complete Hawkins RC2 runs at reference times with a single SE(3) fit."""
import argparse
import csv
from decimal import Decimal
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


REFERENCE = Path(__file__).resolve().parents[1] / 'data/Long_Corridor_Rosbag/ground_truth_path.csv'


def load(path, reference=False):
    data = np.loadtxt(path, dtype=str, ndmin=2, delimiter=',' if reference else None,
                      skiprows=int(reference))
    if data.shape[1] != 8 or len(data) < 2:
        raise ValueError(f'{path}: expected time, xyz, xyzw')
    # Never parse an absolute seconds timestamp as a float before differencing.
    times = (data[:, 0].astype(np.int64) if reference else
             np.array([int(Decimal(t) * 10**9) for t in data[:, 0]], dtype=np.int64))
    values = data[:, 1:].astype(float)
    if (not np.isfinite(values).all() or np.any(np.diff(times) <= 0) or
            np.max(abs(np.linalg.norm(values[:, 3:], axis=1) - 1.)) > .01):
        raise ValueError(f'{path}: invalid poses or unordered times')
    return times, values[:, :3], Rotation.from_quat(values[:, 3:])


def rms(errors):
    return np.sqrt(np.mean(errors**2))


def score(reference, trajectory, lio=False):
    times, xyz, rotations = trajectory
    stamps, ref, attitude = reference
    keep = (stamps >= times[0]) & (stamps <= times[-1])
    # Scan-end LIO and image-timed LIVO have distinct clocks. Require
    # complete coverage for the requested mode, even for an individual file.
    count, matches = (2735, 1367) if lio else (2756, 1366)
    if (len(times) != count or len(stamps) != 1385 or keep.sum() != matches or
            np.diff(times).max() > 200000000):
        raise ValueError(f'Expected a full RC2 replay ({count} poses, {matches}/1385 reference samples, no gaps)')
    t = (times - times[0]) * 1.e-9
    query = (stamps[keep] - times[0]) * 1.e-9
    measured = np.column_stack([np.interp(query, t, column) for column in xyz.T])
    orientation = Slerp(t, rotations)(query)
    ref, attitude = ref[keep], attitude[keep]
    a, b = measured - measured.mean(0), ref - ref.mean(0)
    u, _, vt = np.linalg.svd(a.T @ b)
    rotation = vt.T @ np.diag([1., 1., np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    align = (Rotation.from_matrix(rotation) if hasattr(Rotation, 'from_matrix')
             else Rotation.from_dcm(rotation))
    errors = np.linalg.norm(align.apply(a) - b, axis=1)
    rotation_errors = (attitude.inv() * (align * orientation)).as_rotvec()

    def rpe(k, seconds):
        if np.max(abs(query[k:] - query[:-k] - seconds)) > .05:
            raise ValueError('Unexpected RC2 reference cadence')
        target = attitude[:-k].inv().apply(ref[k:] - ref[:-k])
        relative = orientation[:-k].inv().apply(measured[k:] - measured[:-k])
        return rms(np.linalg.norm(relative - target, axis=1))

    # Project the 20 s relative error onto the reference chord. Report
    # both corridor traversals separately, retaining all windows >= 5 m.
    def longitudinal(start, end):
        elapsed = (stamps[keep] - stamps[0]) * 1.e-9
        chord = ref[99:] - ref[:-99]
        distance = np.linalg.norm(chord, axis=1)
        selected = (elapsed[:-99] >= start) & (elapsed[99:] <= end) & (distance >= 5.)
        if not selected.any():
            raise ValueError('No moving windows in corridor interval')
        body = orientation[:-99].inv().apply(measured[99:] - measured[:-99])
        residual = attitude[:-99].apply(body) - chord
        along = np.sum(residual[selected] * chord[selected], axis=1) / distance[selected]
        return rms(along)

    return dict(poses=len(times), matched=len(query), ate_rmse_m=rms(errors),
                ate_p95_m=np.percentile(errors, 95), ate_max_m=errors.max(),
                rot_rmse_deg=np.rad2deg(rms(np.linalg.norm(rotation_errors, axis=1))),
                rpe1_rmse_m=rpe(5, 1), rpe20_rmse_m=rpe(99, 20),
                ax_95=longitudinal(95, 125), ax_150=longitudinal(150, 185))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path, nargs='+', help='TUM world-from-IMU poses in seconds')
    parser.add_argument('--reference', type=Path, default=REFERENCE, help='RC2 reference CSV, nanoseconds')
    parser.add_argument('--lio', action='store_true', help='Require the full RC2 LiDAR-only update clock')
    args = parser.parse_args()
    reference = load(args.reference, reference=True)
    clock, rows = None, []
    for path in args.trajectory:
        pose = load(path)
        if clock is not None and not np.array_equal(clock, pose[0]):
            parser.error(f'{path}: trajectory timestamps differ from the first input')
        clock = pose[0]
        rows.append(dict(tum=str(path), **score(reference, pose, args.lio)))
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)


if __name__ == '__main__':
    main()
