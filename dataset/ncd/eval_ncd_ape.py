#!/usr/bin/env python3
"""Report translation APE after rigid alignment of overlapping trajectories."""

import argparse
from pathlib import Path
import sys

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORKSPACE / "scripts"))
import ncd_common as ncd

DEFAULT_RIG = WORKSPACE / ".deps/src/halo_description/urdf/halo.urdf.xacro"


def read_reference(path, rig):
    with path.open() as source:
        is_ncd_csv = any(line.strip().startswith("#sec,nsec,") for line in source)
    if is_ncd_csv:
        return ncd.read_gt(path, ncd.base_imu(rig))
    return ncd.read_tum(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("est", type=Path, help="estimated IMU trajectory in TUM format")
    parser.add_argument("gt", type=Path, help="NCD Base ground-truth CSV or same-frame TUM reference")
    parser.add_argument("--rig", type=Path, default=DEFAULT_RIG,
                        help="Base-to-IMU URDF or HALO xacro used for NCD CSV (default: workspace HALO model)")
    args = parser.parse_args()
    try:
        estimate = ncd.read_tum(args.est)
        reference = read_reference(args.gt, args.rig)
        matched = []
        for stamp, pose in zip(estimate.times, estimate.poses):
            truth = reference.at(stamp)
            if truth is not None:
                matched.append((stamp, pose[:3, 3], truth[:3, 3]))
        if len(matched) < 10:
            raise ValueError(f"too few matched poses ({len(matched)}/{len(estimate.times)}, need at least 10)")
        times, positions, truth = zip(*matched)
        positions, truth = np.asarray(positions), np.asarray(truth)
        alignment = ncd.fit_rigid(positions, truth)
        aligned = positions @ alignment[:3, :3].T + alignment[:3, 3]
        errors = np.linalg.norm(aligned - truth, axis=1)
    except (OSError, ValueError, TypeError, KeyError, np.linalg.LinAlgError) as error:
        parser.exit(2, f"APE evaluation failed: {error}\n")

    print(f"poses={len(times)} overlap={times[0]/ncd.NS:.3f}..{times[-1]/ncd.NS:.3f} "
          f"unmatched={len(estimate.times) - len(times)}")
    print(f"APE trans: rmse={np.sqrt(np.mean(errors**2)):.4f} mean={errors.mean():.4f} "
          f"median={np.median(errors):.4f} max={errors.max():.4f} (m)")


if __name__ == "__main__":
    main()
