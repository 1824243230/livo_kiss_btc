#!/usr/bin/env python3
"""Offline spatial smoothing of a completed RC2 corridor run.

Uses all visits, including future observations. Does not modify the mapper,
ROS outputs or original TUM files. No reference trajectory is used.
"""
import argparse
from decimal import Decimal
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def smooth_field(points, corrections, width, rotation=None):
    """Regress local frame changes on the map with density normalization.

    At query x, neighbor j predicts the offset c_j + (R_j-I)(x-x_j).
    Transport before averaging to reproduce rigid coordinate changes exactly.
    Construct weights in row blocks to bound memory when the rig stands still.
    """
    tree = cKDTree(points)
    n = len(points)
    block = max(1, 1_000_000 // n)

    def neighbors():
        for i in range(0, n, block):
            rows = slice(i, i+block)
            w = cKDTree(points[rows]).sparse_distance_matrix(
                tree, 3. * width, output_type='coo_matrix')
            w.data = np.exp(-.5 * (w.data / width)**2)
            yield rows, w.tocsr()

    density = np.empty((n, 1))
    for rows, weights in neighbors():
        density[rows] = np.asarray(weights.sum(axis=1))
    xyz = points - points[0]
    design = corrections
    if rotation is not None:
        a = rotation - np.eye(3)
        b = corrections - np.einsum('nij,nj->ni', a, xyz)
        design = np.column_stack((b, a.reshape(n, 9)))
    scaled = design / density
    averaged = np.empty_like(scaled)
    for rows, weights in neighbors():
        averaged[rows] = (weights @ scaled) / (weights @ (1. / density))
    if rotation is None:
        return averaged
    return averaged[:, :3] + np.einsum('nij,nj->ni', averaged[:, 3:].reshape(n, 3, 3), xyz)


def refine(raw, gyro, corridor, width):
    """Input rows are xyz and xyzw on a common clock in three frames."""
    if (raw.ndim != 2 or raw.shape[1] != 7 or len(raw) < 2 or
            gyro.shape != raw.shape or corridor.shape != raw.shape or
            not np.isfinite(width) or width <= 0.):
        raise ValueError('Invalid pose dimensions or spatial width')
    for path in (raw, gyro, corridor):
        if (not np.isfinite(path).all() or
                np.any(abs(np.linalg.norm(path[:, 3:], axis=1) - 1.) > .001)):
            raise ValueError('Invalid position or orientation')

    # GyroHeading rotates each raw displacement by its midpoint correction.
    # Equal step lengths alone cannot detect an unrelated trajectory.
    rotation = Rotation.from_quat(gyro[:, 3:]) * Rotation.from_quat(raw[:, 3:]).inv()
    angles = rotation.as_rotvec()
    yaw = np.unwrap(angles[:, 2])
    xyz = raw[:, :3]
    predicted = Rotation.from_euler('z', .5*(yaw[1:]+yaw[:-1])).apply(np.diff(xyz, axis=0))
    if (np.max(abs(angles[:, :2])) > 1e-6 or
            not np.allclose(np.diff(gyro[:, :3], axis=0), predicted, atol=1e-6, rtol=1e-6)):
        raise ValueError('Expected the heading-only trajectory of this run')
    relative = Rotation.from_quat(corridor[:, 3:]) * Rotation.from_quat(gyro[:, 3:]).inv()
    if (np.max(np.abs(relative.as_rotvec())) > 1e-6 or
            np.linalg.norm(corridor[0, :3]-xyz[0]) > 1e-6):
        raise ValueError('Corridor poses do not match this run')

    # Use the full sequence of causal local transforms. Preserve the first
    # position, and keep the gyro heading instead of averaging orientations.
    field = smooth_field(xyz, corridor[:, :3]-xyz, width, rotation.as_matrix())
    result = corridor.copy()
    result[:, :3] = xyz + field - field[0]
    if not np.isfinite(result).all():
        raise ValueError('Nonfinite corrected trajectory')
    return result


def run(directory, width=4.):
    labels = None
    paths = []
    for name in ('raw', 'gyro', 'corridor'):
        data = np.loadtxt(directory/(name+'_trajectory.tum'), dtype=str, ndmin=2)
        if data.shape[1] != 8:
            raise ValueError('Expected TUM timestamp xyz xyzw')
        if labels is None:
            labels = data[:, 0]
            ns = np.array([int(Decimal(s)*10**9) for s in labels], dtype=np.int64)
            if np.any(np.diff(ns) <= 0) or np.any(np.diff(ns) > 200001000):
                raise ValueError('Unordered poses or pose gap')
        elif not np.array_equal(labels, data[:, 0]):
            raise ValueError('Pose clocks must agree')
        paths.append(data[:, 1:].astype(float))
    result = refine(*paths, width)
    with (directory/'offline_trajectory.tum').open('x') as stream:
        for label, row in zip(labels, result):
            print(label, *(f'{x:.12f}' for x in row), file=stream)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--width', type=float, default=4., help='Gaussian width in metres')
    args = parser.parse_args()
    run(args.directory, args.width)
