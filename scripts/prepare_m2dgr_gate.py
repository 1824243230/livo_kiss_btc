#!/usr/bin/env python3
"""Build a sensor-only M2DGR gate_01 bag with scan-start Velodyne stamps."""
import argparse
from collections import Counter
import heapq
import json
from pathlib import Path

import numpy as np
import rosbag
import rospy
from sensor_msgs.msg import PointField


LIDAR = "/velodyne_points"
CAMERA = "/camera/color/image_raw/compressed"
IMU = "/handsfree/imu"
COUNTS = {LIDAR: 1722, CAMERA: 2490, IMU: 24545}


def rebase_scan(msg):
    """Move the minimum signed time to the header, preserving point stamps."""
    field = next((f for f in msg.fields if f.name == "time"), None)
    if not field or field.datatype != PointField.FLOAT32 or field.count != 1:
        raise ValueError("Expected one float32 time field in seconds")
    raw = bytearray(msg.data)
    offsets = np.ndarray((msg.height, msg.width), buffer=raw, offset=field.offset,
                         strides=(msg.row_step, msg.point_step),
                         dtype=">f4" if msg.is_bigendian else "<f4")
    if offsets.size == 0 or not np.isfinite(offsets).all():
        raise ValueError("Empty scan or invalid point times")
    first = float(offsets.min())
    negative = int(np.count_nonzero(offsets < 0))
    shift_ns = round(first * 1e9)
    sec, ns = divmod(msg.header.stamp.to_nsec() + shift_ns, 10**9)
    msg.header.stamp = rospy.Time(sec, ns)
    offsets -= first
    msg.data = bytes(raw)
    return negative, offsets.size, shift_ns, float(offsets.max())


def prepare(source, output):
    active = Path(str(output) + ".active")
    if output.exists() or active.exists():
        raise FileExistsError(f"Choose a fresh output path for {output}")
    counts = Counter()
    heap = []
    previous = {}
    intervals = {t: [] for t in COUNTS}
    shifts, durations = [], []
    negative = total = last_written = 0
    with rosbag.Bag(str(source)) as src, rosbag.Bag(str(active), "w") as dst:
        for idx, (topic, msg, record) in enumerate(src.read_messages(topics=list(COUNTS))):
            if topic == LIDAR:
                n, size, shift, duration = rebase_scan(msg)
                total += size
                negative += n
                shifts.append(shift)
                durations.append(duration)
            stamp = msg.header.stamp.to_nsec()
            if topic in previous:
                intervals[topic].append((stamp - previous[topic]) / 1e6)
            previous[topic] = stamp
            counts[topic] += 1
            heapq.heappush(heap, (stamp, idx, topic, msg))
            # Receive time differs across sensors. Buffer one second for ordering.
            while heap and heap[0][0] <= record.to_nsec() - 10**9:
                ts, _, name, m = heapq.heappop(heap)
                if ts < last_written:
                    raise ValueError("Out-of-order message outside reorder buffer")
                dst.write(name, m, m.header.stamp)
                last_written = ts
        for ts, _, name, m in sorted(heap):
            if ts < last_written:
                raise ValueError("Out-of-order message at end of bag")
            dst.write(name, m, m.header.stamp)
        if counts != COUNTS or not negative:
            raise ValueError(f"Expected the original gate_01 recording, got {counts}")
    active.rename(output)
    return dict(messages=counts, points=total, negative_time_points=negative,
                header_shift_ns_min_max=[min(shifts), max(shifts)],
                scan_duration_s_min_max=[min(durations), max(durations)],
                interval_ms_min_median_max={t: np.percentile(z, [0, 50, 100]).tolist()
                                            for t, z in intervals.items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    out = args.out or args.source.with_name("gate_01_livo.bag")
    print(json.dumps(prepare(args.source, out), indent=2))
