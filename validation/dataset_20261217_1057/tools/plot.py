#!/usr/bin/python3
"""Render each analysis/<group>/*/errors.csv comparison without recomputing alignment."""
import argparse
import csv
from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np


HERE = Path(__file__).resolve().parents[1]
INK, MUTED, GRID = "#172c41", "#536a7b", "#dfe7ed"
MODES = {
    "recommended": ("Recommended", "#376cbb"),
    "native": ("Native", "#376cbb"),
    "directional": ("Directional", "#d08015"),
    "robust": ("Robust", "#00876e"),
}
GAP_NS = 200_000_000


def load(path):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"No scored samples in {path}")
    data = {k: np.array([row[k] for row in rows], dtype=np.int64 if k == "stamp_ns" else float)
            for k in ("stamp_ns", "t_s", "gt_x", "gt_y", "est_x", "est_y", "pos_cm", "rot_deg")}
    if any(not np.isfinite(v).all() for v in data.values()):
        raise ValueError(f"Nonfinite samples in {path}. Check the replay before scoring.")
    delta = np.diff(data["stamp_ns"])
    if np.any(delta <= 0) or np.any(np.diff(data["t_s"]) <= 0):
        raise ValueError(f"Non-increasing sample times in {path}")
    data["breaks"] = np.flatnonzero(delta > GAP_NS) + 1
    return data


def trace(ax, data, x, y, **style):
    # Insert an extra break rather than dropping either end of a gap.
    x, y = (np.insert(data[key], data["breaks"], np.nan) for key in (x, y))
    ax.plot(x, y, **style)


def rmse(values):
    scale = max(1., np.max(np.abs(values)))
    result = scale * np.sqrt(np.mean((values / scale)**2))
    return f"{result:,.3f}" if result < 10000 else f"{result:.2e}"


def style(ax):
    for side, spine in ax.spines.items():
        spine.set_visible(side in ("left", "bottom"))
        spine.set_color(GRID)
    ax.tick_params(length=0, pad=7, colors=MUTED, labelsize=9)
    ax.grid(color=GRID, linewidth=.65)
    ax.set_axisbelow(True)
    ax.xaxis.set_major_locator(MaxNLocator(6))
    ax.yaxis.set_major_locator(MaxNLocator(5))


def error_scale(ax, series):
    # Preserve all outliers. A logarithmic tail keeps other methods legible
    # if one track diverges far beyond its peers.
    peak = max(np.max(v) for v in series)
    typical = max(.01, min(np.percentile(v, 90) for v in series))
    if peak > 20 * typical:
        knee = 10. ** np.ceil(np.log10(typical))
        option = "linthreshy" if tuple(map(int, mpl.__version__.split(".")[:2])) < (3, 3) else "linthresh"
        ax.set_yscale("symlog", **{option: knee})
        powers = int(np.ceil(np.log10(peak / knee)))
        step = max(1, (powers + 3) // 4)
        ticks = [0, knee] + [knee * 10.**k for k in range(step, powers + 1, step)]
        ax.set_yticks(ticks)
        ax.set_yticklabels([f"{v:g}" for v in ticks])
        ax.set_ylim(0, 1.15 * peak)
        return f"Log scale above {knee:g}"
    ax.set_ylim(0, 1.08 * peak if peak else 1)
    return ""


def title(group):
    if group == "hilti":
        return "Hilti exp18   /   Lower gallery"
    route, _, camera = group.partition("_")
    return f"Quad {route.title()}   /   {camera}" if camera else group


def render(group, tracks):
    fig = plt.figure(figsize=(14, 8), facecolor="white")
    fig.text(.055, .931, "LIVO    /    FRONT-END EVALUATION", fontsize=10, weight="bold", color=MUTED)
    fig.text(.053, .868, title(group.name), fontsize=23, weight="bold", color=INK)
    fig.text(.055, .821, "IMU poses   ·   Rigid SE(3) alignment   ·   Loop closure off",
             color=MUTED, fontsize=10)
    columns = [.533, .727, .846, .965]
    for j, name in enumerate(("Mode", "Poses", "Position RMSE", "Attitude RMSE")):
        fig.text(columns[j], .946, name, fontsize=9, ha="right" if j else "left", color=MUTED)
    for i, (mode, data) in enumerate(tracks.items()):
        label, color = MODES[mode]
        y = .906 - .043 * i
        fig.add_artist(Line2D([.533, .558], [y+.006, y+.006], transform=fig.transFigure,
                              linewidth=2.7, color=color))
        fig.text(.568, y, label, fontsize=10.5, weight="bold", color=color)
        metrics = (f"{len(data['stamp_ns']):,}", rmse(data["pos_cm"])+" cm", rmse(data["rot_deg"])+"°")
        for x, text in zip(columns[1:], metrics):
            fig.text(x, y, text, ha="right", fontsize=10.5, color=INK)
    fig.add_artist(Line2D([.055, .965], [.777, .777], transform=fig.transFigure, color=GRID))

    plan = fig.add_axes([.070, .161, .376, .509])
    pos = fig.add_axes([.549, .457, .416, .213])
    rot = fig.add_axes([.549, .125, .416, .213])
    for ax in (plan, pos, rot):
        style(ax)
    fig.text(.055, .710, "Trajectory in the horizontal plane", fontsize=13, weight="bold", color=INK)
    ref = next(iter(tracks.values()))
    for mode, data in tracks.items():
        trace(plan, data, "est_x", "est_y", color=MODES[mode][1], lw=1.5, alpha=.84)
    trace(plan, ref, "gt_x", "gt_y", color=INK, lw=1.2, ls=(0, (4, 3)), label="Ground truth")
    for i, label, marker in [(0, "First scored", "o"), (-1, "Last scored", "s")]:
        plan.plot(ref["gt_x"][i], ref["gt_y"][i], marker, ms=7, label=label,
                  color=INK, mec=INK, mfc="white" if i == 0 else INK, zorder=5)
    plan.legend(ncol=3, loc="upper center", bbox_to_anchor=(.5, -.19), frameon=False, fontsize=9)
    plan.set_xlabel("X (m)", color=MUTED)
    plan.set_ylabel("Y (m)", color=MUTED)
    # Keep equal metric scales. Limit only the map if a divergent estimate
    # would otherwise shrink the reference trajectory to a point.
    gt = np.array([ref["gt_x"], ref["gt_y"]])
    extent = max(1., np.ptp(gt, axis=1).max())
    xy = np.hstack([gt] + [np.array([d["est_x"], d["est_y"]]) for d in tracks.values()])
    if np.ptp(xy, axis=1).max() > 2.5 * extent:
        xy = gt
        fig.text(.055, .683, "Map zoomed to ground truth. Error plots include all samples.",
                 color="#995409", fontsize=8.5)
    center = (xy.max(axis=1) + xy.min(axis=1)) / 2
    span = np.maximum(1., np.ptp(xy, axis=1)) * .57
    plan.set_xlim(center[0] - span[0], center[0] + span[0])
    plan.set_ylim(center[1] - span[1], center[1] + span[1])
    plan.set_aspect("equal", adjustable="datalim")

    times = np.concatenate([d["t_s"] for d in tracks.values()])
    for ax, field, label, y in [(pos, "pos_cm", "Position error (cm)", .710),
                                 (rot, "rot_deg", "Attitude error (°)", .376)]:
        for mode, data in tracks.items():
            trace(ax, data, "t_s", field, color=MODES[mode][1], lw=1.08, alpha=.86)
        ax.set_xlim(times.min(), max(times.max(), times.min()+.1))
        scale = error_scale(ax, [d[field] for d in tracks.values()])
        fig.text(.533, y, label, fontsize=13, weight="bold", color=INK)
        fig.text(.965, y, scale, ha="right", fontsize=9, color=MUTED)
    rot.set_xlabel("Elapsed time (s)", color=MUTED)
    fig.text(.549, .030, "Lines break at gaps longer than 0.2 s. RMSE uses every scored pose.",
             fontsize=9, color=MUTED)
    output = group / "comparison.png"
    fig.savefig(output, dpi=150)
    plt.close(fig)
    print(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis", type=Path, default=HERE / "analysis", help="Directory of scored groups")
    args = parser.parse_args()
    groups = sorted({p.parent.parent for p in args.analysis.glob("*/*/errors.csv")})
    if not groups:
        parser.error(f"No scored groups in {args.analysis}")
    for group in groups:
        tracks = {mode: load(group / mode / "errors.csv") for mode in MODES
                  if (group / mode / "errors.csv").is_file()}
        if tracks:
            render(group, tracks)


if __name__ == "__main__":
    main()
