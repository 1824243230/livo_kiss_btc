#!/usr/bin/env python3
"""Score gate_01 frontend poses at both the Xsens and Handsfree origins."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


RIG = Path(__file__).resolve().parents[1] / "docs/experiments/m2dgr-gate/calibration.yaml"


def read_tum(path):
    a = np.loadtxt(path, ndmin=2)
    if (a.shape[1] != 8 or len(a) < 3 or not np.isfinite(a).all()
            or np.any(np.diff(a[:, 0]) <= 0)
            or np.max(np.abs(np.linalg.norm(a[:, 4:], axis=1) - 1)) > 1e-4):
        raise ValueError(f"Expected finite increasing TUM poses with unit quaternions: {path}")
    return a


def xsens_poses(est, rig):
    # Use only the measured mounting transform and the estimated orientation.
    T_HX = np.linalg.inv(rig["imu"]["T_L_S"]) @ rig["ground_truth"]["T_L_S"]
    R_WH = Rotation.from_quat(est[:, 4:])
    x = est.copy()
    x[:, 1:4] += R_WH.apply(T_HX[:3, 3])
    x[:, 4:] = (R_WH * Rotation.from_matrix(T_HX[:3, :3])).as_quat()
    return x


def match_times(gt, est):
    # Nearest reference sample, zero offset, 10 ms maximum, as in evo_ape.
    j = np.searchsorted(gt, est).clip(1, len(gt)-1)
    j -= np.abs(gt[j-1] - est) <= np.abs(gt[j] - est)
    dt = gt[j] - est
    if np.max(abs(dt)) > .01 or np.any(np.diff(j) <= 0):
        raise ValueError("Incomplete or duplicate associations; check sequence and timestamps")
    return j, dt


def score(ref, est):
    # Subtract ECEF origin before fitting to avoid large-coordinate roundoff.
    ref = ref - ref[0]
    a = est - est.mean(axis=0)
    b = ref - ref.mean(axis=0)
    u, s, vt = np.linalg.svd(a.T @ b)
    if s[1] <= 1e-12:
        raise ValueError("Degenerate trajectory alignment")
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    aligned = a @ rot + ref.mean(axis=0)
    error = np.linalg.norm(aligned - ref, axis=1)
    stats = dict(rmse_m=np.sqrt(np.mean(error**2)), mean_m=error.mean(),
                 median_m=np.median(error), p95_m=np.percentile(error, 95), max_m=error.max())
    return stats, aligned, error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path, help="Handsfree raw_trajectory.tum")
    parser.add_argument("--gt", type=Path, default=Path("dataset/gate/gate_01.txt"))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rig = yaml.safe_load(RIG.read_text())
    for name in ("xsens_estimated.tum", "handsfree_estimated.tum", "errors.csv", "summary.json"):
        if (args.out / name).resolve() in (args.trajectory.resolve(), args.gt.resolve()):
            raise ValueError("Evaluation outputs must be separate from both input trajectories")
    if hashlib.sha256(args.gt.read_bytes()).hexdigest() != rig["ground_truth"]["sha256"]:
        raise ValueError("Ground truth does not match the official M2DGR gate_01 file")
    gt, est = read_tum(args.gt), read_tum(args.trajectory)
    xsens = xsens_poses(est, rig)
    idx, dt = match_times(gt[:, 0], est[:, 0])
    ref = gt[idx, 1:4]
    raw_stats, _, raw_error = score(ref, est[:, 1:4])
    stats, aligned, error = score(ref, xsens[:, 1:4])
    info = dict(sequence="M2DGR gate_01", alignment="SE(3)", scale=1,
                reference_poses=len(gt), matched_poses=len(idx),
                start_s=est[0, 0], end_s=est[-1, 0], duration_s=np.ptp(est[:, 0]),
                max_association_ms=1000*np.max(abs(dt)), time_offset_s=0,
                xsens=stats, handsfree_direct=raw_stats)
    args.out.mkdir(parents=True, exist_ok=True)
    # Eigen's aligned columns can contain consecutive spaces, which the
    # strict TUM reader in evo rejects. Preserve the original decimal strings.
    with (args.out / "handsfree_estimated.tum").open("w") as out:
        for line in args.trajectory.read_text().splitlines():
            fields = line.partition("#")[0].split()
            if fields:
                out.write(" ".join(fields) + "\n")
    np.savetxt(args.out / "xsens_estimated.tum", xsens, fmt="%.9f")
    np.savetxt(args.out / "errors.csv",
               np.column_stack([est[:, 0], dt, ref-ref[0], aligned, error, raw_error]),
               delimiter=",", fmt="%.9f", comments="",
               header="timestamp,dt_s,gt_dx,gt_dy,gt_dz,est_dx,est_dy,est_dz,ape_m,ape_direct_m")
    report = json.dumps(info, indent=2, allow_nan=False)
    (args.out / "summary.json").write_text(report + "\n")
    print(report)


if __name__ == "__main__":
    main()
