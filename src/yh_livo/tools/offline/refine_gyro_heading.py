#!/usr/bin/env python3
"""Offline heading refinement for gravity-aligned world-from-IMU TUM poses.

This uses the complete trajectory, including its end. The mapper also provides
a separate, causal gyro_trajectory.tum. Always start this refiner from raw poses.
"""
import argparse
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

from imu_velocity import refine_velocity


def _integral(t, values):
    return np.r_[0., np.cumsum(.5 * np.diff(t) * (values[1:] + values[:-1]))]


def _smooth(t, y):
    # Uniform-time Gaussian smoothing, even when the camera cadence varies.
    grid = np.linspace(t[0], t[-1], len(t))
    smooth = gaussian_filter1d(np.interp(grid, t, y), 2. / (grid[1] - grid[0]), mode='nearest')
    return np.interp(t, grid, smooth)


def _revisits(p):
    """Select separated return pairs, retaining their measured offset."""
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    if distance[-1] < 20.:
        return []
    samples = np.unique(np.searchsorted(distance, np.arange(0., distance[-1], .5)))
    pairs = samples[cKDTree(p[samples]).query_pairs(1.5, output_type='ndarray')]
    pairs = pairs[distance[pairs[:, 1]] - distance[pairs[:, 0]] >= 20.]
    separation = np.linalg.norm(p[pairs[:, 1]] - p[pairs[:, 0]], axis=1)
    used, selected = set(), []
    for i, j in pairs[np.argsort(separation)]:
        cells = (int(distance[i] // 2.), int(distance[j] // 2.))
        if used.isdisjoint(cells):
            selected.append((i, j))
            used.update(cells)
    return selected


def _bias_fit(t, p, drift, pairs):
    """Fit a slowly varying rate bias that preserves existing revisit geometry."""
    i, j = np.asarray(pairs).T
    rate = (drift[-1] - drift[0]) / t[-1]
    nodes = np.linspace(0., t[-1], max(3, round(t[-1] / 60.) + 1))
    start = np.full(len(nodes), rate * 1.e4)
    # In the horizontal plane unit complex multiplication rotates each edge.
    z = p[:, 0] + 1j * p[:, 1]
    steps, offsets = np.diff(z), z[j] - z[i]

    def angles(x):
        return drift - _integral(t, np.interp(t, nodes, x) * 1.e-4)

    def residual(x):
        a = angles(x)
        q = np.r_[0j, np.cumsum(steps * np.exp(.5j * (a[1:] + a[:-1])))]
        discrepancy = (q[j] - q[i] - offsets * np.exp(.5j * (a[i] + a[j]))) / .10
        # Apply pseudo-Huber to vector norms, preserving world-axis invariance.
        e = discrepancy * np.sqrt(2. / (1. + np.hypot(1., abs(discrepancy))))
        # Biases are in units of 0.1 mrad/s. Tolerate 0.5 deg relative yaw.
        b = np.r_[np.diff(x) / 2., (x - start) / 10., (a[j] - a[i]) / np.deg2rad(.5)]
        return np.r_[e.real, e.imag, b * np.sqrt(2. / (1. + np.hypot(1., b)))]

    fit = least_squares(residual, start, max_nfev=100)
    if not fit.success or not np.isfinite(fit.x).all():
        raise ValueError("Revisit optimization did not converge")
    return angles(fit.x)


def refine_heading(raw, imu, mode='revisit'):
    """Return N×8 TUM rows using M×7 IMU rows (seconds, rad/s, m/s²)."""
    raw, imu = np.asarray(raw, dtype=float), np.asarray(imu, dtype=float)
    if mode not in ('constant', 'revisit'):
        raise ValueError("Expected constant or revisit mode")
    for x, columns in ((raw, 8), (imu, 7)):
        if (x.ndim != 2 or x.shape[1] != columns or len(x) < 3 or
                not np.isfinite(x).all() or np.any(np.diff(x[:, 0]) <= 0.)):
            raise ValueError("Expected finite, ordered poses and inertial samples")
    t, ti = raw[:, 0] - raw[0, 0], imu[:, 0] - raw[0, 0]
    if np.any(np.diff(t) > .200001) or ti[0] > 0 or ti[-1] < t[-1]:
        raise ValueError("Pose gap or insufficient IMU coverage")
    start = np.searchsorted(ti, 0., side='right') - 1
    end = np.searchsorted(ti, t[-1])
    if np.max(np.diff(ti[start:end+1])) > .020001:
        raise ValueError("IMU gap exceeds 20 ms")
    if np.max(abs(np.linalg.norm(raw[:, 4:], axis=1) - 1.)) > .01:
        raise ValueError("Invalid pose quaternion")
    rotations = Rotation.from_quat(raw[:, 4:])
    grid = np.union1d(t, ti[start+1:end])
    gyro = np.column_stack([np.interp(grid, ti, v) for v in imu[:, 1:4].T])
    vertical = Slerp(t, rotations)(grid).apply(gyro)[:, 2]
    integrated = _integral(grid, vertical)[np.searchsorted(grid, t)]
    increments = (rotations[1:] * rotations[:-1].inv()).as_rotvec()[:, 2]
    drift = integrated - np.r_[0., np.cumsum(increments)]
    p = raw[:, 1:4]
    pairs = _revisits(p) if mode == 'revisit' else []
    if len(pairs) >= 4:
        angle = _bias_fit(t, p, _smooth(t, drift), pairs)
    else:
        angle = _smooth(t, drift - drift[-1] * t / t[-1])
    angle -= angle[0]
    steps = Rotation.from_euler('z', .5 * (angle[1:] + angle[:-1])).apply(np.diff(p, axis=0))
    result = raw.copy()
    result[1:, 1:4] = p[0] + np.cumsum(steps, axis=0)
    result[:, 4:] = (Rotation.from_euler('z', angle) * rotations).as_quat()
    return result


def read_imu(path, topic, epoch, offset):
    import rosbag
    rows = []
    with rosbag.Bag(str(path)) as bag:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            w, a = msg.angular_velocity, msg.linear_acceleration
            rows.append((msg.header.stamp.to_sec() - epoch + offset,
                         w.x, w.y, w.z, a.x, a.y, a.z))
    return np.asarray(rows)


def save(path, stamps, poses):
    with path.open('x') as stream:
        for stamp, pose in zip(stamps, poses):
            print(stamp, *(f'{value:.12f}' for value in pose[1:]), file=stream)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path, help='Gravity-aligned raw_trajectory.tum')
    parser.add_argument('bag', type=Path, help='ROS1 bag containing unmodified IMU messages')
    parser.add_argument('output', type=Path, help='New heading-only TUM file')
    parser.add_argument('--topic', default='/imu/data')
    parser.add_argument('--imu-offset', type=float, default=0., help='Seconds added to IMU stamps')
    parser.add_argument('--mode', choices=['constant', 'revisit'], default='revisit')
    parser.add_argument('--velocity-output', type=Path, help='Experimental second TUM with changed step lengths')
    parser.add_argument('--states', type=Path, help='Matching mat_out.txt')
    parser.add_argument('--gravity-norm', type=float)
    parser.add_argument('--initial-acc-norm', type=float, help='Initialized acceleration norm from mapper log')
    args = parser.parse_args()
    if args.velocity_output:
        if any(x is None for x in (args.states, args.gravity_norm, args.initial_acc_norm)):
            parser.error('Velocity refinement needs --states, --gravity-norm and --initial-acc-norm')
        if args.output.resolve() == args.velocity_output.resolve():
            parser.error('Use separate output files')
    for path in (args.output, args.velocity_output):
        if path and path.exists():
            parser.error(f'Output already exists: {path}')
    rows = np.loadtxt(args.trajectory, dtype=str, ndmin=2)
    if not rows.size:
        parser.error('Empty trajectory')
    poses = rows.astype(float)
    epoch = poses[0, 0]
    poses[:, 0] -= epoch
    imu = read_imu(args.bag, args.topic, epoch, args.imu_offset)
    heading = refine_heading(poses, imu, args.mode)
    if args.velocity_output:
        corrected = heading.copy()
        corrected[:, 1:4] = refine_velocity(poses, heading, imu, np.loadtxt(args.states),
                                           args.gravity_norm, args.initial_acc_norm)
        save(args.velocity_output, rows[:, 0], corrected)
    save(args.output, rows[:, 0], heading)
    print(f'Processed {len(imu)} IMU samples and {len(heading)} poses. Heading output {args.output}')


if __name__ == '__main__':
    main()
