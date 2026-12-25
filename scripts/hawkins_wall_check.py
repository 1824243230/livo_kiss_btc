#!/usr/bin/python3
"""Hawkins RC2 *offline* range consistency check; never run as an estimator.

For a rigid static plane the absolute change in normal distance is at most
the Euclidean chord of the same sensor. A negative chord-minus-range-change
is a conditional inconsistency, not a correction to apply. Plane identity,
sensor origins, timing, the common-normal approximation, beam calibration,
and surface relief can all affect this check. Raw geometry, IMU and calibration
alone select echoes, fit normals and associate times. Trajectories are read
afterwards. Supports the reserved PointCloud2[2::3] and all-echo cross-check.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import interp1d
from scipy.spatial.transform import Rotation, Slerp
import yaml

# Seconds from the first reference epoch, used only to delimit the diagnostics.
EPOCH_NS = 1517157219794140100
LEGS = {"outbound": (95., 122., 1), "return": (151., 179., -1)}


def read_frames(bag, config, phase):
    import rosbag

    ext = yaml.safe_load(config.read_text())["extrin_calib"]
    rot = np.reshape(ext["extrinsic_R"], (3, 3))
    translation = np.asarray(ext["extrinsic_T"])
    ims, scans = [], {leg: [] for leg in LEGS}
    with rosbag.Bag(str(bag)) as stream:
        for topic, m, _ in stream.read_messages(topics=["/imu/data", "/velodyne_points"]):
            stamp = (m.header.stamp.to_nsec()-EPOCH_NS)*1e-9
            if topic == "/imu/data":
                w = m.angular_velocity
                ims.append((stamp, w.x, w.y, w.z))
                continue
            for leg, (lo, hi, direction) in LEGS.items():
                if not lo-.2 <= stamp <= hi+.1:
                    continue
                fields = [(f.name, f.offset, f.datatype) for f in m.fields]
                expected = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7),
                            ("intensity", 12, 7), ("ring", 16, 4), ("time", 18, 7)]
                if fields != expected or m.point_step != 22 or m.is_bigendian:
                    raise ValueError("Unexpected VLP-16 PointCloud2 layout")
                p = np.frombuffer(m.data, dtype="<3f4,<f4,<u2,<f4")
                if phase != "all":
                    p = p[int(phase)::3]
                x, y, _ = p["f0"].T
                sel = (direction*x > 9.) & (abs(y) < .25*abs(x))
                p = p[sel]
                times = stamp+p["f3"].astype(float)
                scans[leg].append(np.column_stack((times, p["f2"], p["f0"]@rot.T+translation)))

    imu = np.asarray(ims)
    t, w = imu[:, 0], imu[:, 1:]
    stationary = (t >= 126.5) & (t < 129.5)
    if (stationary.sum() < 500 or np.max(w[stationary].std(0)) > .01 or
            np.diff(t).min() <= 0. or np.diff(t).max() > .02):
        raise ValueError("Insufficient gyro coverage or quiet interval")
    bias = w[stationary].mean(0)
    increments = Rotation.from_rotvec(((w[1:]+w[:-1])*.5-bias)*np.diff(t)[:, None])
    orientations = np.empty((len(t), 3, 3))
    orientations[0] = np.eye(3)
    for k, step in enumerate(increments.as_matrix()):
        orientations[k+1] = orientations[k] @ step
    gyro = Slerp(t, Rotation.from_matrix(orientations))
    for leg, rows in scans.items():
        data = np.concatenate(rows)
        data = data[np.argsort(data[:, 0])]
        data[:, 2:] = gyro(data[:, 0]).apply(data[:, 2:])
        # A narrow view of the end wall is acquired within a few ms.
        scans[leg] = [g for g in np.split(data, np.where(np.diff(data[:, 0]) > .025)[0]+1)
                      if len(g) >= 5 and LEGS[leg][0] <= np.median(g[:, 0]) <= LEGS[leg][1]]
    return scans, bias


def unit(vec):
    return vec / np.linalg.norm(vec)


def cluster(frame, axis):
    """Farthest supported group. Bypass sparse returns through doorway gaps."""
    p = frame[:, 2:]
    z = p @ axis
    ids = np.argsort(z)[::-1]
    top = z[ids[0]]
    for i, idx in enumerate(ids):
        if z[idx] < top - 3. or i+5 > len(ids):
            break
        if z[idx]-z[ids[i+4]] > .3:
            continue
        sel = ids[(z[ids] <= z[idx]) & (z[ids] >= z[idx]-.40)]
        if len(sel) < 5:
            continue
        q = p[sel]
        _, s, vt = np.linalg.svd(q-q.mean(0), full_matrices=False)
        spread = s/len(q)**.5
        if spread[0] < .40 or np.ptp(frame[sel, 0]) > .015:
            continue
        nr = int((np.unique(frame[sel, 1], return_counts=True)[1] >= 2).sum())
        normal = None
        if (nr >= 2 and spread[1] >= .22 and spread[2] <= .11 and
                abs(vt[-1] @ axis) > np.cos(np.deg2rad(12.))):
            normal = vt[-1] * np.sign(vt[-1] @ axis)
        return np.median(frame[sel, 0]), q, normal
    return None


def detect(frames):
    far = np.array([q[np.linalg.norm(q[:, 2:], axis=1).argmax(), 2:] for q in frames])
    axis = unit(np.median(far/np.linalg.norm(far, axis=1)[:, None], axis=0))
    for _ in range(2):
        patches = [p for p in (cluster(g, axis) for g in frames) if p is not None]
        normals = np.array([n for _, _, n in patches if n is not None])
        if len(normals) < 10:
            raise ValueError("Too few independently supported 2D end-wall patches")
        axis = unit(np.median(normals, axis=0))
    points = []
    for t, q, n in patches:
        if n is not None and n @ axis < np.cos(np.deg2rad(8.)):
            continue
        points.append([t, np.median(q @ axis), float(n is not None)])
    data = np.array(points)
    # Require three other visits within a local time / speed gate. Do not
    # regress the depths against poses or use a motion model to fill gaps.
    dist = np.abs(data[:, None, :2]-data[None, :, :2])
    support = (dist[:, :, 0] <= .35) & (dist[:, :, 1] <= 5.*dist[:, :, 0]+.2)
    return data[support.sum(1) >= 4], axis


def pairs(track, dt, multi):
    t = track[:, 0]
    eligible = track[:, 2] > 0 if multi else np.ones(len(t), bool)
    # A dropout or excessive depth jump invalidates association across it.
    gap = np.diff(t)
    breaks = (gap > .5) | (np.abs(np.diff(track[:, 1])) > 5.*gap+.25)
    segments = np.r_[0, np.cumsum(breaks)]
    out, used = [], set()
    for i in np.flatnonzero(eligible):
        j = int(np.argmin(np.abs(t-t[i]-dt)))
        if segments[i] != segments[j]:
            continue
        if not eligible[j] or abs(t[j]-t[i]-dt) > .055 or i in used or j in used:
            continue
        out.append((i, j))
        used.update([i, j])
    return np.array(out, dtype=int).reshape(-1, 2)


def load(path, reference):
    if reference:
        a = np.loadtxt(path, delimiter=",", skiprows=1)
        t = (a[:, 0]-EPOCH_NS)*1e-9
    else:
        a = np.loadtxt(path)
        t = a[:, 0]-EPOCH_NS*1e-9
    if (np.diff(t) <= 0.).any() or not np.isfinite(a).all():
        raise ValueError(f"Invalid trajectory {path}")
    return interp1d(t, a[:, 1:4], axis=0, bounds_error=True)


def score(track, paths, dt, multi):
    indices = pairs(track, dt, multi)
    if not len(indices):
        return {"pairs": 0}
    i, j = indices.T
    delta = abs(track[j, 1]-track[i, 1])
    result = {"pairs": len(i),
              "first_endpoint_s": [float(track[i, 0].min()), float(track[i, 0].max())],
              "second_endpoint_s": [float(track[j, 0].min()), float(track[j, 0].max())],
              "median_depth_change_m": float(np.median(delta))}
    for name, value in paths.items():
        p = value(track[:, 0])
        chord = np.linalg.norm(p[j]-p[i], axis=1)
        diff = chord-delta
        result[name] = {"chord_minus_depth_m_p10_p50_p90": np.percentile(diff, [10, 50, 90]).tolist(),
                        "below_minus_0.5m": int((diff < -.5).sum())}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.cwd(), help="yh_livo workspace")
    parser.add_argument("--bag", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--phase", choices=["0", "1", "2", "all"], default="2")
    parser.add_argument("trajectories", type=Path, nargs="*")
    args = parser.parse_args()
    scans, bias = read_frames(args.bag or args.root/"outputs/hawkins_team/input/livo.bag",
                              args.config or args.root/"src/yh_livo/config/long_corridor.yaml",
                              args.phase)
    tracks = {leg: detect(frames) for leg, frames in scans.items()}
    paths = {"reference": load(args.reference or args.root/"data/Long_Corridor_Rosbag/ground_truth_path.csv", True)}
    for path in args.trajectories:
        paths[str(path)] = load(path, False)
    report = {"phase": args.phase, "gyro_bias_rad_s": bias.tolist(),
              "assumption": "One static common end plane; single-ring groups use a shared normal."}
    for leg, (track, normal) in tracks.items():
        report[leg] = {"normal": normal.tolist(), "frames": len(track),
                       "two_dimensional_patches": int(track[:, 2].sum()),
                       "largest_gap_s": float(np.diff(track[:, 0]).max()),
                       "20s_shared_normal": score(track, paths, 20., False),
                       "15s_shared_normal": score(track, paths, 15., False),
                       "10s_multiring_only": score(track, paths, 10., True)}
    print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
