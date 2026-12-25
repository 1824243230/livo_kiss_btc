#!/usr/bin/env python3
"""Prepare NTNU ARL's 2023 Fyllingsdalen flight for yh_livo (ROS 1)."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


SHA256 = "f7fe86385ed80675929e1ee45808738cfa0386cb3129b10d1b4753aba1e6d1f7"
META = "/os_cloud_node/metadata"
PACKETS = "/os_cloud_node/lidar_packets"
TRIGGER = "/sensor_sync_node/trigger_2"
IMU = "/vectornav_node/uncomp_imu"
RADAR = "/radar/cloud"
CLOUD = "/os_cloud_node/points"
NS = 1_000_000_000

# Match the registered PCL fields in yh_livo/include/preprocess.h.
POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
                  ("t", "<u4"), ("reflectivity", "<u2"), ("ring", "u1"),
                  ("ambient", "<u2"), ("range", "<u4")], align=True)
TYPES = {np.dtype("f4"): PointField.FLOAT32, np.dtype("u4"): PointField.UINT32,
         np.dtype("u2"): PointField.UINT16, np.dtype("u1"): PointField.UINT8}
FIELDS = [PointField(name, offset, TYPES[dtype], 1)
          for name, (dtype, offset) in POINT.fields.items()]


def verify_source(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(4 << 20), b""):
            digest.update(chunk)
    if digest.hexdigest() != SHA256:
        raise ValueError("Unexpected source SHA-256, refusing to apply NTNU tunnel calibration")


def export_references(dest, metadata):
    source = Path(__file__).resolve().parents[1] / "docs/experiments/ntnu-tunnel"
    files = {name: (source / name).read_bytes()
             for name in ("README.md", "calibration.yaml", "ground_truth/status.yaml")}
    files["ouster_metadata.json"] = metadata.encode("utf-8")
    for name, data in files.items():
        path = dest / name
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            if path.read_bytes() != data:
                raise FileExistsError(f"Refusing to overwrite a different file at {path}")
        else:
            path.write_bytes(data)


def column_times(raw_ns, triggers):
    # NTNU dev/sensor_sync_replay: each 10 Hz pulse increments the seconds
    # counter. Use the observed trigger time on BOTH sides of the rollover.
    count, offset = np.divmod(np.asarray(raw_ns, dtype=np.int64), NS)
    index = count - 1 - 54  # trigger_2.frame_id starts at 54 on this flight
    if index.min() < 0 or index.max() >= len(triggers):
        raise ValueError("Missing trigger for a LiDAR column")
    stamp = triggers[index] + offset
    if np.any(np.diff(stamp) <= 0) or not 99_000_000 < stamp[-1] - stamp[0] < 101_000_000:
        raise ValueError("Invalid scan timing")
    return stamp


def point_cloud(scan, xyz_lut, stamps, channels):
    ranges = scan.field(channels.RANGE)
    # Keep valid first returns in acquisition order (column, then ring).
    col, ring = np.nonzero(ranges.T)
    points = np.zeros(len(col), dtype=POINT)
    points["x"], points["y"], points["z"] = xyz_lut(scan)[ring, col].T
    points["intensity"] = scan.field(channels.SIGNAL)[ring, col]
    points["reflectivity"] = scan.field(channels.REFLECTIVITY)[ring, col]
    points["ambient"] = scan.field(channels.NEAR_IR)[ring, col]
    points["range"] = ranges[ring, col]
    points["ring"] = ring
    points["t"] = stamps[col] - stamps[0]
    sec, nsec = divmod(int(stamps[0]), NS)
    header = Header(seq=scan.frame_id, stamp=rospy.Time(sec, nsec), frame_id="os_sensor")
    return PointCloud2(header=header, height=1, width=len(points), fields=FIELDS,
                       point_step=POINT.itemsize, row_step=points.nbytes,
                       is_bigendian=False, is_dense=True, data=points.tobytes())


def convert(bag, metadata, output):
    from ouster import client  # ouster-sdk 0.10.0

    info = client.SensorInfo(metadata)
    xyz_lut = client.XYZLut(info)  # metres in os_sensor, factory transform included
    pulses = {}
    auxiliary = []
    imu_stamps = []
    for topic, msg, _ in bag.read_messages(topics=[TRIGGER, IMU, RADAR]):
        if topic == TRIGGER:
            pulses[int(msg.frame_id)] = msg.stamp.to_nsec()
        else:
            stamp = msg.header.stamp.to_nsec()
            auxiliary.append((stamp, topic, msg))
            if topic == IMU:
                imu_stamps.append(stamp)
    if sorted(pulses) != list(range(54, 3296)) or np.any(np.diff(imu_stamps) <= 0):
        raise ValueError("Unexpected trigger or IMU sequence")
    triggers = np.array([pulses[k] for k in sorted(pulses)], dtype=np.int64)
    auxiliary.sort(key=lambda record: record[0])
    # PacketMsg is a serialized uint8[] with a four-byte length prefix.
    packets = (client.LidarPacket(raw[1][4:], info)
               for _, raw, _ in bag.read_messages(topics=[PACKETS], raw=True))
    scans = client.Scans(client.Packets(packets, info), complete=True, timeout=None)
    frames, returns, cursor = 0, 0, 0
    previous_end = imu_stamps[0]
    active = output.with_suffix(".bag.active")
    if output.exists() or active.exists():
        raise FileExistsError(f"Select a fresh directory for {output.name}")
    with rosbag.Bag(str(active), "w") as dst:
        for scan in scans:
            if scan.frame_id != 97 + frames:
                raise ValueError(f"Unexpected complete frame {scan.frame_id}")
            stamps = column_times(scan.timestamp, triggers)
            if stamps[0] <= previous_end or stamps[-1] > imu_stamps[-1]:
                raise ValueError(f"IMU coverage or scan order error at {scan.frame_id}")
            previous_end = stamps[-1]
            while cursor < len(auxiliary) and auxiliary[cursor][0] <= stamps[0]:
                _, topic, msg = auxiliary[cursor]
                dst.write(topic, msg, msg.header.stamp)
                cursor += 1
            cloud = point_cloud(scan, xyz_lut, stamps, client.ChanField)
            dst.write(CLOUD, cloud, cloud.header.stamp)
            frames += 1
            returns += cloud.width
            if frames % 500 == 0:
                print(f"{frames} scans decoded", flush=True)
        for _, topic, msg in auxiliary[cursor:]:
            dst.write(topic, msg, msg.header.stamp)
    if frames != 3241:
        raise ValueError(f"Expected 3241 complete frames, got {frames}")
    active.rename(output)
    print(f"{output}: {frames} scans, {returns} first returns, {len(imu_stamps)} IMU samples")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--out", type=Path, help="Defaults to the source bag directory")
    parser.add_argument("--decode", action="store_true", help="Also create tunnel_lio.bag")
    args = parser.parse_args()
    verify_source(args.bag)
    dest = args.out or args.bag.parent
    dest.mkdir(parents=True, exist_ok=True)
    with rosbag.Bag(str(args.bag)) as bag:
        records = [m.data for _, m, _ in bag.read_messages(topics=[META])]
        if len(records) != 3 or len(set(records)) != 1:
            raise ValueError("Missing or inconsistent Ouster metadata")
        metadata = records[0]
        print("Verified NTNU ARL tunnel.bag and Ouster", json.loads(metadata)["sensor_info"]["prod_sn"])
        export_references(dest, metadata)
        if args.decode:
            convert(bag, metadata, dest / "tunnel_lio.bag")


if __name__ == "__main__":
    main()
