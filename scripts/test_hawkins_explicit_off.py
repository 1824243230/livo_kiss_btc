#!/usr/bin/python3
"""Optional Noetic integration check after the full RC2 runs. No scoring."""
import argparse
import ctypes
import json
import os
from pathlib import Path
import select
from unittest.mock import patch

import yaml

import hawkins_recovery as h


def prefix(folder, n):
    h.validate_seal(folder, {'observer.jsonl', 'observations.csv', 'pose_validity.jsonl'})
    messages = [json.loads(s) for s in (folder/'observer.jsonl').read_text().splitlines()]
    streams = []
    for topic in (h.ODOM, '/tf'):
        rows = [x for x in messages if x['topic'] == topic][:n]
        h.require(len(rows) == n, 'incomplete topic')
        for row in rows:
            h.verify_payload(row)
        streams.append([(x['source_ns'], x['digest']) for x in rows])
    obs = h.read_table(folder/'observations.csv')[:n]
    h.require(len(obs) == n, 'incomplete admission log')
    return streams, [(r['header_ns'], r['solved'], r['admitted']) for r in obs]


def run(root, dest):
    files = h.inputs()
    info = h.check(root/'new', files)
    dest.mkdir(parents=True)
    config = yaml.safe_load(files['config'].read_text())
    h.require('recovery' not in config['saif'], 'expected default configuration')
    config['saif']['recovery'] = {'mode': 'off'}
    override = dest/'explicit.yaml'
    override.write_text(yaml.safe_dump(config))
    out = dest/'capture'
    # IN_OPEN observes the inode, including reads via the dataset symlink.
    # Do not move, chmod, or read the user's reference to test isolation.
    ref = h.ROOT/'dataset/Long_Corridor_Rosbag/ground_truth_path.csv'
    libc = ctypes.CDLL(None, use_errno=True)
    fd = libc.inotify_init1(os.O_CLOEXEC | os.O_NONBLOCK)
    if fd < 0:
        raise OSError(ctypes.get_errno(), 'inotify_init1')
    try:
        if libc.inotify_add_watch(fd, os.fsencode(ref), 0x20) < 0:
            raise OSError(ctypes.get_errno(), 'watch reference file')
        with patch.object(h, 'inputs', return_value=dict(files, config=override)):
            h.capture(out, 'B', dict(info, explicit_off=h.sha(override)), suffix=0)
        h.require(not select.select([fd], [], [], 0)[0], 'reference opened during capture')
    finally:
        os.close(fd)
    h.check(root/'new', files)
    params = yaml.safe_load((out/'params.yaml').read_text())
    h.require(params['/laserMapping/saif/recovery/mode'] == 'off', 'missing explicit off')
    h.require(not (out/'recovery_events.csv').exists(), 'off generated diagnostics')
    h.dump(out/'sealed.json', {p.name: h.sha(p) for p in out.iterdir() if p.is_file()})
    n = len(h.read_table(out/'observations.csv'))
    h.require(n >= 100, 'insufficient coverage')
    data = prefix(out, n)
    controls = ['B0-1', 'B-1', 'S-1']
    for group in controls:
        h.require(data == prefix(root/'runs'/group, n), 'prefix mismatch with '+group)
    result = dict(explicit_off=True, reference_opens=0, matched_events=n, identical_to=controls)
    h.dump(dest/'check.json', result)
    print(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=h.BASE)
    parser.add_argument('--dest', type=Path, required=True)
    args = parser.parse_args()
    run(args.root.resolve(), args.dest.resolve())
