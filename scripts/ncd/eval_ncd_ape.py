#!/usr/bin/env python3
"""Report translation APE after rigid alignment of overlapping trajectories."""

import argparse
from pathlib import Path
import re
import sys

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORKSPACE / "scripts"))
import ncd_common as ncd

DEFAULT_RIG = WORKSPACE / ".deps/src/halo_description/urdf/halo.urdf.xacro"
RUNS = WORKSPACE / "src/yh_livo/Log/ncd_direct"
QUAD_GT_FILES = {seq: f"gt-nc-quad-{seq}.csv" for seq in ("easy", "medium")}


def read_reference(path, rig):
    with path.open() as source:
        header = next((line.strip() for line in source if line.strip()), "")
    if header.startswith("#sec,nsec,"):
        return ncd.read_gt(path, ncd.base_imu(rig))
    reference = ncd.read_tum(path)
    # The TUM copies shipped alongside the Quad bags still describe the Base frame.
    if path.name in QUAD_GT_FILES.values() and WORKSPACE / "dataset" in path.resolve().parents:
        return ncd.Trajectory(reference.times, reference.poses @ ncd.base_imu(rig))
    return reference


def latest_trajectories(root):
    latest = {}
    paths = sorted(root.rglob("raw_trajectory.tum"), key=lambda p: p.stat().st_mtime_ns, reverse=True)
    for path in paths:
        log_path = path.with_name("launch.log")
        if not path.stat().st_size or not log_path.is_file():
            continue
        log = log_path.read_bytes()
        if b"process has finished cleanly" not in log or not re.search(
                rb"\[ DIRECT BAG \] finished: imu=[1-9]\d* lidar=[1-9]\d* img=[1-9]\d*", log):
            continue
        bag = re.search(rb"\[ DIRECT BAG \] in-process replay: [^\r\n]*-quad-(easy|medium)\.bag\b", log)
        if bag:
            latest.setdefault(bag[1].decode(), path)
            if len(latest) == len(QUAD_GT_FILES):
                break
    return latest


def evaluate(est, gt, rig):
    estimate = ncd.read_tum(est)
    reference = read_reference(gt, rig)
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

    print(f"poses={len(times)} overlap={times[0]/ncd.NS:.3f}..{times[-1]/ncd.NS:.3f} "
          f"unmatched={len(estimate.times) - len(times)}")
    print(f"APE trans: rmse={np.sqrt(np.mean(errors**2)):.4f} mean={errors.mean():.4f} "
          f"median={np.median(errors):.4f} max={errors.max():.4f} (m)")


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        "With no paths, score the latest completed replay for each available Quad sequence "
        "under src/yh_livo/Log/ncd_direct."))
    parser.add_argument("est", nargs="?", type=Path, help="estimated IMU trajectory in TUM format")
    parser.add_argument("gt", nargs="?", type=Path, help="NCD Base CSV, bundled Quad ground truth in TUM format, or IMU-frame TUM reference")
    parser.add_argument("--rig", type=Path, default=DEFAULT_RIG,
                        help="Base-to-IMU URDF or HALO xacro for NCD ground truth (default: workspace HALO model)")
    args = parser.parse_args()
    if (args.est is None) != (args.gt is None):
        parser.error("supply both est and gt, or omit both to evaluate the latest local results")
    try:
        if args.est is not None:
            evaluate(args.est, args.gt, args.rig)
            return
        latest = latest_trajectories(RUNS)
        if not latest:
            parser.exit(2, f"No completed Quad replay in {RUNS}. Run run_ncd_direct.sh both first, or supply est and gt.\n")
        for seq, gt_name in QUAD_GT_FILES.items():
            if seq not in latest:
                print(f"Quad-{seq}: no completed replay in {RUNS}", file=sys.stderr)
                continue
            print(f"Quad-{seq}: {latest[seq]}")
            evaluate(latest[seq], WORKSPACE / "dataset/ground_truth" / gt_name, args.rig)
    except (OSError, ValueError, TypeError, KeyError, np.linalg.LinAlgError) as error:
        parser.exit(2, f"APE evaluation failed: {error}\n")


if __name__ == "__main__":
    main()
