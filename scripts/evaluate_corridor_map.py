#!/usr/bin/env python3
"""Audit the Hawkins RC2 online map against the supplied body trajectory.

--frames is in raw PCD insertion order. Each frame stores a little-endian
int64 stamp in ns, uint32 count and count IMU-frame float32 XYZ triples.
Zero-count frames retain their header. The GT-projected reference shares the
mapper's selected, deskewed returns. It cannot verify ranging or deskewing.
"""
import argparse
from pathlib import Path
import struct

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

import ncd_common as c


HEADER = struct.Struct('<qI')


def read_map(path):
    """Memory-map packed PCL XYZ/XYZI data. Never drop invalid points."""
    with path.open('rb') as stream:
        header = {}
        while 'DATA' not in header:
            line = stream.readline(4096)
            if not line or len(line) == 4096:
                raise ValueError(f'{path}: invalid PCD header')
            row = line.decode('ascii').split()
            if row and not row[0].startswith('#'):
                header[row[0]] = row[1:]
        offset = stream.tell()
    fields = header['FIELDS']
    n, width = int(header['POINTS'][0]), len(fields)
    if (fields not in (['x', 'y', 'z'], ['x', 'y', 'z', 'intensity'])
            or header['SIZE'] != ['4']*width or header['TYPE'] != ['F']*width
            or header.get('COUNT', ['1']*width) != ['1']*width
            or header['DATA'] != ['binary'] or n <= 0
            or int(header['WIDTH'][0])*int(header['HEIGHT'][0]) != n
            or offset + n*width*4 != path.stat().st_size):
        raise ValueError(f'{path}: expected nonempty binary PCL XYZ or XYZI')
    xyz = np.memmap(path, dtype='<f4', mode='r', offset=offset, shape=(n, width))[:, :3]
    if not np.isfinite(xyz).all():
        raise ValueError(f'{path}: nonfinite XYZ')
    return xyz


def match_poses(trajectory, reference):
    track = c.read_tum(trajectory)
    rows = np.loadtxt(reference, dtype=str, delimiter=',', skiprows=1, ndmin=2)
    if rows.shape != (1385, 8):
        raise ValueError('expected a complete 1385-pose Hawkins reference')
    stamps = rows[:, 0].astype(np.int64)
    gt = rows[:, 1:].astype(float)
    times, poses = track.times, track.poses
    keep = (times[0] <= stamps) & (stamps <= times[-1])
    if (len(times) != 2756 or keep.sum() != 1366 or np.diff(times).max() > 200000000
            or times[0] < stamps[0] or times[-1] > stamps[-1]
            or (np.diff(stamps) <= 0).any() or np.diff(stamps).max() > 300000000
            or not np.isfinite(gt).all() or (abs(np.linalg.norm(gt[:, 3:], axis=1)-1) > .01).any()):
        raise ValueError('incomplete RC2 trajectory coverage or invalid reference')

    # Fit at reference times exactly once. Use the same transform for every map.
    t = (times-times[0]) / c.NS
    ref_t = (stamps-times[0]) / c.NS
    matched = np.column_stack([np.interp(ref_t[keep], t, p) for p in poses[:, :3, 3].T])
    alignment = c.rigid(c.fit_rigid(matched, gt[keep, :3]))
    error = matched @ alignment[:3, :3].T + alignment[:3, 3] - gt[keep, :3]
    # For the reference cloud, interpolate GT at each actual insertion event.
    gt_p = np.column_stack([np.interp(t, ref_t, p) for p in gt[:, :3].T])
    gt_r = Slerp(ref_t, Rotation.from_quat(gt[:, 3:]))(t).as_matrix()
    result = dict(poses=len(times), matched=len(error), T_reference_map=alignment.tolist(),
                  ate_rmse_m=float(np.sqrt(np.mean(np.sum(error**2, axis=1)))))
    return track, alignment, gt_p, gt_r, result


def summarize(distances):
    """Keep all distances in metres, including the tails outside both thresholds."""
    return {'n': len(distances), 'rmse_m': float(np.sqrt(np.mean(distances**2))),
            'p95_m': float(np.percentile(distances, 95)), 'max_m': float(distances.max()),
            'coverage_0.2m': float(np.mean(distances <= .2)),
            'coverage_0.3m': float(np.mean(distances <= .3))}


def project(frames, track, raw, gt_p, gt_r, result):
    reference = np.empty(raw.shape, dtype=float)
    ranges = np.empty(len(raw), dtype=float)
    offset = empty = 0
    max_error = 0.
    with frames.open('rb') as stream:
        for i, (stamp, pose) in enumerate(zip(track.times, track.poses)):
            header = stream.read(HEADER.size)
            if len(header) != HEADER.size:
                raise ValueError(f'frame {i}: missing header')
            ns, count = HEADER.unpack(header)
            if abs(ns-int(stamp)) > 1000 or count > len(raw)-offset:
                raise ValueError(f'frame {i}: unexpected time or point count')
            if not count:
                empty += 1
                continue
            local = np.fromfile(stream, dtype='<f4', count=count*3)
            if len(local) != count*3 or not np.isfinite(local).all():
                raise ValueError(f'frame {i}: missing or nonfinite IMU points')
            local = local.reshape(count, 3)
            rows = slice(offset, offset+count)
            expected = local @ pose[:3, :3].T + pose[:3, 3]
            residual = np.linalg.norm(expected-raw[rows], axis=1).max()
            # This is a load/serialization check, not an accuracy threshold.
            if residual > 1.e-4:
                raise ValueError(f'frame {i}: PCD disagrees with the main pose by {residual:g} m')
            max_error = max(max_error, float(residual))
            ranges[rows] = np.linalg.norm(local.astype(float), axis=1)
            reference[rows] = local @ gt_r[i].T + gt_p[i]
            offset += count
        if stream.read(1) or offset != len(raw):
            raise ValueError('unmatched frame or PCD data')
    result.update(empty_frames=empty, frames_with_points=len(track.times)-empty,
                  max_map_pose_discrepancy_m=max_error)
    return reference, ranges


def nearest(source, target_tree):
    distances = np.empty(len(source))
    for start in range(0, len(source), 100000):
        rows = slice(start, start+100000)
        distances[rows] = target_tree.query(source[rows])[0]
    return summarize(distances)


def check_centroids(raw, saved, leaf):
    """Recompute first-seen voxel order and centroids from the live scan stream."""
    if not np.isfinite(leaf) or leaf <= 0:
        raise ValueError('invalid voxel resolution')
    keys = np.floor(raw.astype(float) / leaf).astype(np.int64)
    _, first, inverse, counts = np.unique(keys, axis=0, return_index=True, return_inverse=True,
                                         return_counts=True)
    if len(saved) != len(first):
        raise ValueError('saved map has a different occupied voxel count')
    means = np.column_stack([np.bincount(inverse.ravel(), weights=v) / counts for v in raw.T])
    diff = np.linalg.norm(means[np.argsort(first)].astype('<f4') - saved, axis=1).max()
    if diff > 1e-5:
        raise ValueError('saved voxel centroids disagree with the registered scans')
    return dict(occupied=len(first), leaf_m=leaf, max_discrepancy_m=float(diff))


def evaluate(trajectory, reference, raw_path, frames, downsampled=None, leaf=None):
    track, align, gt_p, gt_r, result = match_poses(trajectory, reference)
    raw = read_map(raw_path)
    projected, ranges = project(frames, track, raw, gt_p, gt_r, result)
    result.update(independent_ground_truth_cloud=False,
                  reference='Same accepted IMU-frame points transformed by interpolated '
                            'reference body poses. Assumes body=IMU. Shared ranging, '
                            'selection and deskew errors cannot be measured.',
                  scoring='Single scale-fixed trajectory fit at GT times. No cloud fitting '
                          'or trimming. Coverage is the fraction within the named distance.')
    if leaf is not None:
        if downsampled is None:
            raise ValueError('voxel verification requires --downsampled')
        result['voxel_audit'] = check_centroids(raw, read_map(downsampled), leaf)
    ref_tree = cKDTree(projected)
    for name, points in [('raw', raw), ('downsampled', read_map(downsampled) if downsampled else None)]:
        if points is None:
            continue
        aligned = points @ align[:3, :3].T
        aligned += align[:3, 3]
        if name == 'raw':
            errors = np.linalg.norm(aligned-projected, axis=1)
            result['paired'] = summarize(errors)
            bands = np.digitize(ranges, [10., 20., 40.])
            result['paired_by_imu_range'] = {
                label: summarize(errors[bands == i])
                for i, label in enumerate(['0-10m', '10-20m', '20-40m', '40m+'])
                if np.any(bands == i)
            }
        result[name] = dict(map_to_reference=nearest(aligned, ref_tree),
                            reference_to_map=nearest(projected, cKDTree(aligned)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('trajectory', 'reference', 'map', 'frames', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--downsampled', type=Path)
    parser.add_argument('--leaf', type=float, help='verify saved centroids at this voxel size (m)')
    args = parser.parse_args()
    try:
        result = evaluate(args.trajectory, args.reference, args.map, args.frames, args.downsampled, args.leaf)
        c.write_json(args.output, result)
    except (OSError, ValueError, IndexError, KeyError, np.linalg.LinAlgError) as exc:
        parser.error(str(exc))
    print(f"ATE {result['ate_rmse_m']:.4f} m, paired point RMSE {result['paired']['rmse_m']:.4f} m. "
          "Reference uses shared returns, no independent ground truth cloud.")


if __name__ == '__main__':
    main()
