#!/usr/bin/python3
"""Play the rectified Hawkins livo.bag at 1x and audit published poses without GT.

Run inside src/yh_livo/tests/run_ros_test.py with --timeout 420 for an isolated
master. Use --verify --out DIR to recheck a completed capture without ROS.
"""
import argparse
import contextlib
import csv
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import uuid

import numpy as np
import yaml

import audit_sensor_input as audit
from ncd_common import ns as timestamp_ns, read_json, write_json

CAMERA, IMU, LIDAR = "/camera_1/image_rect", "/imu/data", "/velodyne_points"
TOPICS = {CAMERA: "camera", IMU: "imu", LIDAR: "lidar"}
ODOM = "/aft_mapped_to_init"
EXPECTED = {"camera": 2800, "imu": 55957, "lidar": 2777}
OUTPUT_FRAMES = 2756


def require(ok, message):
    if not ok:
        raise ValueError(message)


def mapping_modes(params):
    """Use ROS's resolved booleans, including overrides and alternate launch spellings."""
    options = params.get("corridor_mapping", {})
    enabled, audit_enabled = options.get("enabled", False), options.get("audit", False)
    require(isinstance(enabled, bool) and isinstance(audit_enabled, bool)
            and (enabled or not audit_enabled), "invalid corridor mapping configuration")
    return enabled, audit_enabled


def scan_duration_ns(msg, config):
    """End of retained Velodyne points, matching the mapper's non-feature path."""
    require(msg.point_step == 22 and not msg.is_bigendian and not config.get("feature_extract_enabled"),
            "expected packed rectified Velodyne data without feature extraction")
    cloud = np.frombuffer(msg.data, dtype="3f4,f4,u2,f4")[::config["point_filter_num"]]
    xyz, ring, t = cloud["f0"], cloud["f2"], cloud["f3"]
    d2 = (xyz * xyz).sum(axis=1)
    valid = ((d2 > config["blind"]**2) & (d2 <= config["max_range"]**2)
             & (ring < config["scan_line"]) & np.isfinite(t) & (t >= 0))
    end_ms = (t[valid] * config["velodyne_time_scale"]).max()
    return round(float(end_ms) * 1e6)


def column(rows, key):
    return np.array([int(row[key]) for row in rows], dtype=np.int64)


def ready_times(rows, commits):
    """Find when all three inputs covered each image, on both playback clocks."""
    stamps = column(rows, "header_ns")
    offset = column(rows, "plan_ns") - stamps
    require(len(rows) and np.all(offset == offset[0]) and np.all(np.diff(stamps) >= 0)
            and np.all(np.diff(column(rows, "sent_ns")) > 0)
            and np.all(column(rows, "sent_ns") >= column(rows, "plan_ns")), "invalid 1x schedule")
    need = column(commits, "header_ns")
    require(len(need) and np.array_equal(need, column(commits, "stamp_ns")),
            "expected raw image time as commit time")
    ready, sent = np.zeros_like(need), np.zeros_like(need)
    for topic in TOPICS:
        stream = [row for row in rows if row["topic"] == topic]
        headers = column(stream, "header_ns")
        coverage = column(stream, "coverage_ns")
        require(np.all(np.diff(headers) > 0), "nonmonotonic " + topic)
        if topic == LIDAR:
            require(np.all((coverage > headers) & (coverage - headers < 200_000_000)),
                    "invalid scan duration")
        else:
            require(np.array_equal(coverage, headers), "incorrect coverage " + topic)
        indices = np.searchsorted(np.maximum.accumulate(coverage), need)
        require(indices.max() < len(stream), "missing support " + topic)
        if topic == CAMERA:
            require(np.array_equal(headers[-len(need):], need), "camera gap or incomplete tail")
        if topic == IMU:
            for row, end in zip(commits, indices):
                start = end - int(row["imu_count"])
                require(0 <= start <= end, "invalid IMU window")
                digest = 0
                for stamp in headers[start:end+1]:
                    digest = ((digest * 1099511628211) ^ int(stamp)) & audit.MASK64
                require(digest == int(row["imu_hash"]), "IMU boundary mismatch")
        ready = np.maximum(ready, column(stream, "plan_ns")[indices])
        sent = np.maximum(sent, column(stream, "sent_ns")[indices])
    return ready, sent


def percentiles(ns):
    ordered = np.sort(ns)
    return {f"p{p}_ms": float(ordered[(p * len(ns) - 1) // 100]) / 1e6
            for p in (50, 95, 99, 100)}


def latency(ready, received):
    require(len(ready) and ready.shape == received.shape and np.all(ready > 0)
            and np.all(received >= ready) and np.all(np.diff(ready) > 0)
            and np.all(np.diff(received) >= 0), "noncausal or reordered pose")
    lag = received - ready
    growth = (np.median(lag[ready >= ready[-1] - 30_000_000_000])
              - np.median(lag[ready <= ready[0] + 30_000_000_000])) / 1e6
    backlog = bool(growth > 100 or lag[-1] > 1_000_000_000)
    pending = np.arange(1, len(ready) + 1) - np.searchsorted(received, ready)
    stats = percentiles(lag)
    return dict(stats, first_ms=float(lag[0])/1e6, last_ms=float(lag[-1])/1e6,
                median_growth_ms=float(growth), max_pending=int(pending.max()),
                backlog=backlog, passed=not backlog and stats["p95_ms"] < 100)


def check_clouds(scans, commits, points, frame, ready):
    """Check both the insertion mask and per-frame point order on /cloud_registered."""
    admitted = column(commits, "admitted") == 1
    stamps = column(commits, "stamp_ns")[admitted]
    require(len(scans) == len(stamps), "live clouds do not match admitted updates")
    offset = 0
    for scan, stamp in zip(scans, stamps):
        n = scan["count"]
        require(n > 0 and offset + n <= len(points) and scan["frame"] == frame and
                abs(scan["stamp"] - int(stamp)) <= 1000, "map scan time, frame or size mismatch")
        digest = hashlib.sha256(points[offset:offset+n].tobytes()).hexdigest()
        require(digest == scan["digest"], "live cloud differs from saved map")
        offset += n
    require(offset == len(points), "unpublished map data")
    return dict(latency(ready[admitted], column(scans, "received")), frames=len(scans), points=offset)


def check_poses(observed, trace, stamps, raw, session, frame):
    """Bind TF and odometry to the same committed state and the TUM trajectory."""
    require(trace[0]["kind"] == "begin" and trace[0]["version"] == 2
            and trace[-1]["kind"] == "end" and trace[-1]["dropped"] == 0
            and all(row["session"] == session for row in trace), "incomplete pose audit")
    pubs = {ODOM: [], "/tf": []}
    state = None
    count = 0
    for row in trace[1:-1]:
        if row["kind"] == "state":
            state = row
            continue
        count += 1
        require(row["kind"] == "publish" and count == row["publication_id"], "audit gap")
        topic = row["topic"]
        if topic in pubs:
            require(state and all(row[k] == v for k, v in state.items() if k != "kind")
                    and row["valid"] and not row["pending"] and row["continuous"]
                    and row["base_ns"] == row["source_ns"] and row["output"] == "estimate",
                    "pose outside committed state")
            pubs[topic].append(row)
    require(count == trace[-1]["publications"], "incomplete publication ledger")
    require(raw.shape == (len(stamps), 8) and np.all(np.diff(stamps) > 0)
            and np.all(np.abs(raw[:, 0] * 1e9 - stamps) < 1000), "TUM clock mismatch")
    streams = {}
    for topic in pubs:
        stream = streams[topic] = [row for row in observed if row["topic"] == topic]
        require(len(pubs[topic]) == len(stream) == len(stamps), "missing or duplicate " + topic)
        for i, (pub, msg) in enumerate(zip(pubs[topic], stream)):
            require(pub["stream_seq"] == i + 1 and pub["digest"] == msg["digest"]
                    and msg["frame"] == frame and msg["child"] == "aft_mapped"
                    and len(msg["cov"]) == (36 if topic == ODOM else 0)
                    and np.isfinite(msg["cov"]).all()
                    and pub["source_ns"] == msg["source_ns"]
                    and abs(msg["source_ns"] - stamps[i]) < 1000,
                    f"publisher/observer mismatch on {topic} at {i}")
        if topic == ODOM:
            cov = np.asarray([row["cov"] for row in stream]).reshape(-1, 6, 6)
            require(np.allclose(cov, cov.swapaxes(1, 2), atol=1e-10, rtol=1e-8)
                    and np.min(np.linalg.eigvalsh(cov)) >= -1e-10, "invalid odometry pose covariance")
        pose = np.array([row["pose"] for row in stream])
        quat = pose[:, 3:]
        sign = np.sign((quat * raw[:, 4:]).sum(axis=1))
        require(np.all(np.abs(np.linalg.norm(quat, axis=1) - 1) < 1e-6)
                and np.allclose(quat, raw[:, 4:] * sign[:, None], atol=1e-7, rtol=0)
                and np.allclose(pose[:, :3], raw[:, 1:4], atol=1e-7, rtol=0),
                "pose differs from TUM on " + topic)
    require(np.array_equal(column(pubs[ODOM], "state_seq"), column(pubs["/tf"], "state_seq"))
            and np.array_equal(column(pubs[ODOM], "source_ns"), column(pubs["/tf"], "source_ns")),
            "odometry and TF refer to different states")
    return streams


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--verify", action="store_true", help="check an existing capture only")
    parser.add_argument("--bag", type=Path)
    parser.add_argument("--sensor", type=Path)
    parser.add_argument("--camera", type=Path)
    parser.add_argument("--package", default="yh_livo")
    parser.add_argument("--launch", default="mapping_long_corridor.launch")
    parser.add_argument("--frame", default="camera_init")
    parser.add_argument("--arg", default=[], action="append", metavar="KEY:=VALUE")
    args = parser.parse_args(argv)
    args.out = args.out.resolve()
    if not args.verify:
        if not args.bag or not args.sensor:
            parser.error("playback requires --bag and --sensor")
        if args.launch != "mapping_long_corridor.launch" and not args.camera:
            parser.error("mapping_livo_loop.launch requires --camera")
        args.bag = args.bag.resolve()
    return args


def launch_args(args, session):
    command = [args.package, args.launch, "params_file:=" + str(args.out / "config.yaml"),
               "output_dir:=" + str(args.out / "mapping"), "seq_name:=" + session,
               "record_observations:=true", "use_rviz:=false", "save_pcd:=false"]
    if args.launch == "mapping_long_corridor.launch":
        command.append("image_valid_mask:=" + str(args.bag.parent / "valid_mask.png"))
    else:
        command += ["camera_params_file:=" + str(args.camera.resolve()),
                    "calibration_id:=hawkins_vlp16_mei", "loop_enabled:=false"]
    overridden = {arg.partition(":=")[0] for arg in args.arg}
    return command[:2] + [param for param in command[2:] if param.partition(":=")[0] not in overridden] + args.arg


@contextlib.contextmanager
def preserve_logs(package, out, session):
    """The mapper unconditionally opens three debug files in its source tree."""
    root = Path(subprocess.check_output(["rospack", "find", package], text=True).strip()) / "Log"
    root.mkdir(exist_ok=True)
    lock = os.open(root, os.O_RDONLY)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        shared = out / "shared"
        shared.mkdir()
        paths = [root / name for name in ("imu.txt", "mat_pre.txt", "mat_out.txt")]
        require(not any(path.is_symlink() for path in paths), "unsafe shared log path")
        saved = out / "backup"
        saved.mkdir()
        for path in paths:
            if path.exists():
                shutil.copy2(path, saved)
        try:
            yield
        finally:
            for path in paths + list((root / "result").glob(session + "*")):
                if path.is_file():
                    shutil.move(str(path), str(shared / path.name))
                if (saved / path.name).exists():
                    shutil.copy2(saved / path.name, path)
    finally:
        os.close(lock)


def deliver(bag, publishers, proc, config, path):
    with path.open("x", buffering=1) as log:
        log.write("topic,header_ns,coverage_ns,plan_ns,sent_ns,load_ns\n")
        offset, last = None, 0
        previous = time.monotonic_ns()
        for topic, msg, stamp in bag.read_messages():
            ns = msg.header.stamp.to_nsec()
            require(ns == stamp.to_nsec() and ns >= last and topic in publishers, "unexpected input")
            last = ns
            end = ns + scan_duration_ns(msg, config) if topic == LIDAR else ns
            loaded = time.monotonic_ns()
            if offset is None:
                offset = loaded + 100_000_000 - ns
            plan = offset + ns
            delay = plan - time.monotonic_ns()
            if delay > 0:
                time.sleep(delay / 1e9)
            require(proc.poll() is None, "mapper stopped during playback")
            sent = time.monotonic_ns()
            publishers[topic].publish(msg)
            log.write(f"{topic},{ns},{end},{plan},{sent},{loaded-previous}\n")
            previous = time.monotonic_ns()


def capture(args):
    import rosbag
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, Imu, PointCloud2
    from tf2_msgs.msg import TFMessage

    out = args.out
    session = "corridor_" + uuid.uuid4().hex
    mask = args.bag.parent / "valid_mask.png"
    for arg in args.arg:
        if arg.startswith("image_valid_mask:="):
            mask = Path(arg.partition(":=")[2]).resolve()
    require(mask.is_file(), "valid_mask.png missing beside bag")
    config = yaml.safe_load(args.sensor.read_text())
    config["common"].update(image_valid_mask=str(mask), direct_bag_path="")
    config.setdefault("evaluation", {}).update(enabled=True, record_observations=True,
        pose_validity_session=session, pose_validity_wait_for_observer=True)
    out.mkdir(parents=True)
    (out / "config.yaml").write_text(yaml.safe_dump(config))
    launch = launch_args(args, session)
    write_json(out / "manifest.json", dict(session=session, bag=str(args.bag), launch=launch,
                                          frame=args.frame, clock="monotonic_ns", rate=1, exact_camera_time=True))
    rospy.init_node("corridor_observer", disable_signals=True)
    publishers = {k: rospy.Publisher(k, t, queue_size=512)
                  for k, t in zip(TOPICS, (Image, Imu, PointCloud2))}

    def record(topic, msg, received):
        if topic == ODOM:
            p, q, cov = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
        else:
            p, q, cov = msg.transform.translation, msg.transform.rotation, []
        msg.header.seq = 0
        buf = io.BytesIO()
        msg.serialize(buf)
        event = dict(topic=topic, received=received, frame=msg.header.frame_id, child=msg.child_frame_id,
                     source_ns=msg.header.stamp.to_nsec(), digest=hashlib.sha256(buf.getvalue()).hexdigest(),
                     pose=[p.x, p.y, p.z, q.x, q.y, q.z, q.w], cov=cov)
        observer.write(json.dumps(event) + "\n")

    def cloud(msg):
        received = time.monotonic_ns()
        offsets = {field.name: field.offset for field in msg.fields}
        require(not msg.is_bigendian and [offsets[k] for k in "xyz"] == [0, 4, 8]
                and msg.height == 1, "unexpected registered cloud layout")
        xyz = np.ndarray((msg.width, 3), dtype="<f4", buffer=msg.data, strides=(msg.point_step, 4))
        scans.write(json.dumps(dict(frame=msg.header.frame_id, stamp=msg.header.stamp.to_nsec(),
                        received=received, count=msg.width,
                        digest=hashlib.sha256(xyz.tobytes()).hexdigest())) + "\n")

    def transforms(batch):
        received = time.monotonic_ns()
        for transform in batch.transforms:
            if transform.child_frame_id == "aft_mapped":
                record("/tf", transform, received)

    with preserve_logs(args.package, out, session), rosbag.Bag(str(args.bag)) as bag, \
            (out / "observer.jsonl").open("x", buffering=1) as observer, \
            (out / "clouds.jsonl").open("x", buffering=1) as scans, \
            (out / "launch.log").open("x") as log:
        subs = [rospy.Subscriber(ODOM, Odometry, lambda m: record(ODOM, m, time.monotonic_ns()), queue_size=512),
                rospy.Subscriber("/tf", TFMessage, transforms, queue_size=512)]
        proc = subprocess.Popen(["roslaunch", "--skip-log-check"] + launch, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 15

            def await_connections():
                while not all(p.get_num_connections() for p in subs + list(publishers.values())):
                    require(proc.poll() is None and time.monotonic() < deadline, "ROS startup failed, see launch.log")
                    time.sleep(.02)

            await_connections()
            params = rospy.get_param("/laserMapping")
            require(not params["common"].get("direct_bag_path"), "in-process replay enabled")
            _, audit_enabled = mapping_modes(params)
            if audit_enabled:
                subs.append(rospy.Subscriber("/cloud_registered", PointCloud2, cloud, queue_size=128))
                await_connections()
            (out / "params.yaml").write_text(yaml.safe_dump(params))
            prefix = "/laserMapping/evaluation/pose_validity_observer_"
            rospy.set_param(prefix + "ready", session)
            time.sleep(.2)
            deliver(bag, publishers, proc, params["preprocess"], out / "delivery.csv")
            time.sleep(2)
            require(proc.poll() is None, "mapper exited before shutdown")
            rospy.set_param(prefix + "drained", session)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait(timeout=30)
            for sub in subs:
                sub.unregister()


def read_table(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def read_events(path):
    with path.open() as f:
        return [json.loads(line) for line in f]


def verify(out):
    manifest = read_json(out / "manifest.json")
    params = yaml.safe_load((out / "params.yaml").read_text())
    enabled, audit_enabled = mapping_modes(params)
    mapping = out / "mapping"
    rows = read_table(out / "delivery.csv")
    streams = {name: audit.empty_sequence() for name in TOPICS.values()}
    for row in rows:
        audit.observe(streams[TOPICS[row["topic"]]], int(row["header_ns"]))
    actual, camera = audit.read_mapper(out / "launch.log")
    require(actual == streams and {k: v["count"] for k, v in streams.items()} == EXPECTED,
            "incomplete sensor delivery")
    require(camera == dict(queued=EXPECTED["camera"], rate_filtered=0, queue_evictions=0),
            "incomplete image admission")
    commits = read_table(mapping / "observations.csv")
    require(len(commits) == OUTPUT_FRAMES, f"expected {OUTPUT_FRAMES} commits, got {len(commits)}")
    stamps = column(commits, "header_ns")
    ready, actual_ready = ready_times(rows, commits)
    poses = check_poses(read_events(out / "observer.jsonl"), read_events(mapping / "pose_validity.jsonl"),
                        stamps, np.loadtxt(mapping / "raw_trajectory.tum"), manifest["session"], manifest["frame"])
    stats = dict(rate=1, sensors=streams, frames=len(commits), camera_warmup=EXPECTED["camera"]-len(commits),
                 first_ns=int(stamps[0]), last_ns=int(stamps[-1]), pose_consistent=True,
                 load=percentiles(column(rows, "load_ns")),
                 publisher_lateness=percentiles(column(rows, "sent_ns") - column(rows, "plan_ns")))
    if enabled:
        from evaluate_corridor_map import check_centroids, read_map
        require((mapping / "corridor_trajectory.tum").read_bytes() ==
                (mapping / "raw_trajectory.tum").read_bytes(), "primary trajectory lacks correction")
        # Older captures used rounded double timestamps. Verify new ones
        # against the camera clock before any conversion to float seconds.
        exact = manifest.get("exact_camera_time", False)
        if exact:
            with (mapping / "raw_trajectory.tum").open() as stream:
                tum_ns = [timestamp_ns(line.split()[0]) for line in stream if line.strip()]
            require(np.array_equal(tum_ns, stamps) and
                    all(np.array_equal(column(stream, "source_ns"), stamps) for stream in poses.values()),
                    "published or recorded pose timestamp differs from image time")
        saved = read_map(mapping / "corridor_map.pcd")
        stats["map_voxels"] = len(saved)
        if audit_enabled:
            points = read_map(mapping / "corridor_raw.pcd")
            scans = read_events(out / "clouds.jsonl")
            if exact:
                require(np.array_equal(column(scans, "stamp"), stamps[column(commits, "admitted") == 1]),
                        "published cloud timestamp differs from image time")
            stats["cloud"] = check_clouds(scans, commits, points, manifest["frame"], ready)
            # Mirror LIVMapper::readParameters for custom YAMLs without a PCD section.
            leaf = params.get("pcd_save", {}).get("filter_size_pcd", .5)
            stats["voxel_audit"] = check_centroids(points, saved, leaf)
    data = dict(header_ns=stamps, planned_ready_ns=ready, actual_ready_ns=actual_ready)
    for name, topic in (("odom", ODOM), ("tf", "/tf")):
        stream = poses[topic]
        received = column(stream, "received")
        stats[name] = latency(ready, received)
        stats[name + "_from_send"] = latency(actual_ready, received)
        data[name + "_received_ns"] = received
        data[name + "_latency_ns"] = received - ready
        with (out / (name + ".tum")).open("w") as f:
            for row in stream:
                sec, ns = divmod(row["source_ns"], 1_000_000_000)
                print(f"{sec}.{ns:09d}", *row["pose"], file=f)
    with (out / "latency.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(data)
        writer.writerows(zip(*data.values()))
    stats["passed"] = stats["odom"]["passed"] and stats["tf"]["passed"]
    if audit_enabled:
        stats["passed"] = stats["passed"] and stats["cloud"]["passed"]
    write_json(out / "timing.json", stats)
    print(json.dumps(stats, indent=2))
    return stats


if __name__ == "__main__":
    options = parse_args()
    if not options.verify:
        capture(options)
    if not verify(options.out)["passed"]:
        raise SystemExit("pose latency or backlog exceeds the 1x threshold")
