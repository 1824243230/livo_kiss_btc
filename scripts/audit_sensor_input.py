#!/usr/bin/python3
"""Compare sensor header sequences from a bag, the mapper and an optional ROS observer."""
import argparse
import json
from pathlib import Path
import re
import struct

import ncd_common as common

STREAMS = ('camera', 'lidar', 'imu')
FIELDS = ('count', 'first_ns', 'last_ns', 'stamp_hash')
MASK64 = (1 << 64) - 1


def empty_sequence():
    return dict(count=0, first_ns=0, last_ns=0, stamp_hash=14695981039346656037)


def observe(seq, stamp):
    if seq['count'] == 0:
        seq['first_ns'] = stamp
    seq['count'] += 1
    seq['last_ns'] = stamp
    seq['stamp_hash'] = ((seq['stamp_hash'] ^ stamp) * 1099511628211) & MASK64


def read_bag(path, topics):
    import rosbag
    names = {topic: name for name, topic in topics.items()}
    if len(names) != len(STREAMS):
        raise ValueError('sensor topics must be distinct')
    sequences = {key: empty_sequence() for key in STREAMS}
    with rosbag.Bag(str(path)) as bag:
        for topic, message, _ in bag.read_messages(list(names), raw=True):
            sec, nsec = struct.unpack_from('<II', message[1], 4)  # after Header.seq
            observe(sequences[names[topic]], sec * 1_000_000_000 + nsec)
    for name, seq in sequences.items():
        duration = (seq['last_ns'] - seq['first_ns']) * 1e-9
        if seq['count'] < 2 or duration <= 0:
            raise ValueError('missing time coverage for ' + name)
        seq['mean_hz'] = (seq['count'] - 1) / duration
    return dict(bag=str(path.resolve()), topics=topics, streams=sequences)


def read_mapper(path):
    streams = {}
    camera = None
    pattern = re.compile(r'\[ SENSOR INPUT \] (camera|lidar|imu) count=(\d+) first_ns=(\d+) last_ns=(\d+) stamp_hash=(\d+)')
    outcomes = re.compile(r'\[ CAMERA INPUT \] queued=(\d+) rate_filtered=(\d+) queue_evictions=(\d+)')
    with path.open(errors='replace') as f:
        for line in f:
            result = pattern.search(line)
            if result:
                name, *values = result.groups()
                if name in streams:
                    raise ValueError('more than one mapper run in the log')
                streams[name] = dict(zip(FIELDS, map(int, values)))
            camera_result = outcomes.search(line)
            if camera_result:
                camera = dict(zip(('queued','rate_filtered','queue_evictions'), map(int, camera_result.groups())))
    if set(streams) != set(STREAMS) or camera is None:
        raise ValueError('missing mapper sensor summary in ' + str(path))
    return streams, camera


def read_observer(path):
    streams = {name: empty_sequence() for name in STREAMS}
    with path.open() as f:
        for line in f:
            event = json.loads(line)
            name = event['kind']
            if name == 'image':
                name = 'camera'
            if name in streams:
                observe(streams[name], event['ns'])
    return streams


def check(reference, log, events=None):
    native = common.read_json(reference)['streams']
    def matches(streams):
        return {name: all(streams[name][f] == native[name][f] for f in FIELDS) for name in STREAMS}
    actual, camera = read_mapper(log)
    receipts = matches(actual)
    result = dict(reference=str(reference), mapper=actual, mapper_matches_bag=receipts,
                  camera_admission=camera,
                  all_camera_frames_queued=camera['queued'] == native['camera']['count'],
                  native_input=all(receipts.values()) and camera['rate_filtered'] == 0
                  and camera['queue_evictions'] == 0)
    if events:
        observer = read_observer(events)
        result.update(observer=observer, observer_matches_bag=matches(observer))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='action', required=True)
    b = sub.add_parser('bag')
    b.add_argument('bag', type=Path)
    for key in STREAMS:
        b.add_argument('--'+key, required=True)
    c = sub.add_parser('check')
    c.add_argument('reference', type=Path)
    c.add_argument('log', type=Path)
    c.add_argument('--events', type=Path)
    for s in (b,c):
        s.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    if a.action == 'bag':
        result = read_bag(a.bag, {key:getattr(a,key) for key in STREAMS})
    else:
        result = check(a.reference, a.log, a.events)
    common.write_json(a.output, result)
    return 0 if result.get('native_input', True) else 1


if __name__ == '__main__':
    raise SystemExit(main())
