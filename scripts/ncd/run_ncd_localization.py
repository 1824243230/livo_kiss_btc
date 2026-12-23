#!/usr/bin/python3
"""Replay a Quad sequence at 1x against a prior map and record localization evidence."""
import argparse
import json
import math
from pathlib import Path
import sys
import tempfile
import time


WORKSPACE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORKSPACE / "scripts"))
sys.path.insert(0, str(WORKSPACE / "src/yh_livo/tests"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("query", choices=("easy", "medium"), help="sequence to localize")
    parser.add_argument("prior", type=Path, help="prior PCD with an adjacent .pcd.yaml file")
    parser.add_argument("--camera", choices=("cam3", "cam0"), default="cam3")
    parser.add_argument("--tracking-image-rate-hz", type=float, help="fixed-map image update rate (0 uses all images)")
    parser.add_argument("--output", type=Path, help="new run directory")
    args = parser.parse_args()
    if args.tracking_image_rate_hz is not None and (
            not math.isfinite(args.tracking_image_rate_hz) or args.tracking_image_rate_hz < 0):
        parser.error("--tracking-image-rate-hz must be finite and nonnegative")

    import evaluate_ncd as evaluation
    import ncd_common as common
    from ncd_inputs import SEQUENCES, inspect_bag, sensor_profile
    from run_ros_test import run

    prior = args.prior.resolve()
    profile = sensor_profile(args.camera)
    identity = common.map_identity(prior, profile["id"])
    name = SEQUENCES[args.query]
    bag = WORKSPACE / "dataset" / name / (name + ".bag")
    sequence = dict(bag=str(bag), **inspect_bag(bag, profile))
    if args.output:
        output = args.output.resolve()
        common.new_dir(output)
    else:
        parent = WORKSPACE / "src/yh_livo/Log/ncd_localization"
        parent.mkdir(parents=True, exist_ok=True)
        output = Path(tempfile.mkdtemp(prefix=args.query + ".", dir=parent))
    trial = output / args.query / "full/attempt-01"
    common.new_dir(trial)
    command = evaluation.launch_args(args.camera, trial, prior=prior, sim=True,
                                     tracking_image_rate_hz=args.tracking_image_rate_hz)
    libraries = ("yh_livo/fastlivo_mapping", "liblaser_mapping.so", "libimu_proc.so",
                 "liblocalization.so", "libloop_closure.so", "libloop_geometry.so", "libbtc_core.so")
    manifest = output / "manifest.json"
    common.write_json(manifest, dict(
        profile=profile, sequences={args.query: sequence}, query_sequence=args.query,
        tracking_image_rate_hz=args.tracking_image_rate_hz,
        prior=str(prior), prior_sha256=identity, thresholds={"clock_wait_s": 5},
        software_sha256={name: common.sha(WORKSPACE / "devel/lib" / name) for name in libraries},
        current_source_sha256=evaluation.source_identity(),
    ))
    common.write_json(trial / "request.json", dict(
        start="full", plan="full", offset=0., created_ns=time.time_ns(),
        map=identity, manifest_sha256=common.sha(manifest),
    ))
    common.write_json(trial / "launch_command.json", command)
    common.write_json(trial / "params.json", evaluation.effective(command))
    print(f"Query {bag}\nPrior {prior}\nOutput {output}", flush=True)
    worker = [sys.executable, str(WORKSPACE / "scripts/ncd_replay.py"), "--worker",
              str(output), str(trial), "--query", args.query, "--prior", str(prior)]
    rc = run(worker, sequence["end"] - sequence["begin"] + 360)
    if rc:
        print(f"Replay failed. See {trial}", file=sys.stderr)
        return rc
    first_scan = first_pose = None
    count = 0
    with (trial / "events.jsonl").open() as stream:
        for line in stream:
            event = json.loads(line)
            if event["kind"] == "progress" and first_scan is None:
                first_scan = event["ns"]
            if event["kind"] == "pose":
                count += 1
                if first_pose is None:
                    first_pose = event["ns"]
    print(f"Published map poses: {count}")
    if first_pose is None or first_scan is None:
        print(f"Replay completed without a measurable first fix. See {trial}", file=sys.stderr)
        return 3
    elapsed = (first_pose - first_scan) / 1e9
    print(f"First published pose after first processed scan: {elapsed:.3f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
