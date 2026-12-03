#!/usr/bin/env python3
"""Deterministic synthetic geometry with independent metric pose labels."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import random
import tempfile


def write_cloud(path, points):
    header = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
              "TYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\n"
              "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA ascii\n")
    with path.open("w") as stream:
        stream.write(header % (len(points), len(points)))
        for point in points:
            stream.write("%.7f %.7f %.7f\n" % point)


def generate(output, seed):
    output.mkdir(parents=True, exist_ok=False)
    rng = random.Random(seed)
    room = []
    # Three orthogonal surfaces plus an asymmetric interior structure.
    for i in range(61):
        for j in range(41):
            a, b = i * .1, j * .1
            room.extend([(a, b, 0.), (a, 0., b), (0., a, b)])
    for _ in range(1800):
        y, z = rng.uniform(.8, 2.7), rng.uniform(.4, 3.2)
        room.append((2.3 + .15 * z, y, z))
    plane = [(i * .1, j * .1, 0.) for i in range(61) for j in range(61)]
    corridor = [(i * .2, side * 2., j * .1)
                for i in range(151) for j in range(31) for side in (-1, 1)]
    repeated = room + [(x + 30., y, z) for x, y, z in room]
    yaw, translation = .2, (2., -1., .4)
    c, s = math.cos(yaw), math.sin(yaw)
    query = []
    for x, y, z in room:
        x, y, z = x-translation[0], y-translation[1], z-translation[2]
        query.append((c*x+s*y, -s*x+c*y, z))
    clouds = {"observable": room, "query": query, "repeated_rooms": repeated,
              "plane": plane, "corridor": corridor}
    # A separate BTC scene has spaced vertical structures, giving projection
    # occupancy peaks and triangle vertices. Keep the sparse scene unchanged.
    btc_room = []
    for i in range(121):
        for j in range(101):
            btc_room.append((i*.1, j*.1, 0.))
    for i in range(121):
        for j in range(41):
            btc_room.extend([(i*.1, 0., j*.1), (0., i*.1, j*.1)])
    for index, (cx, cy) in enumerate((x, y) for x in (2., 5., 8.) for y in (2., 5., 8.)):
        height = 1.2 + index*.18
        for i in range(13):
            for j in range(int(height/.05)+1):
                a, z = i*.05, j*.05
                btc_room.extend([(cx+a, cy, z), (cx+a, cy+.6, z),
                                 (cx, cy+a, z), (cx+.6, cy+a, z)])
    clouds["btc_observable"] = btc_room
    clouds["rich_query"] = [(c*(x-2.)+s*(y+1.), -s*(x-2.)+c*(y+1.), z-.4)
                            for x, y, z in btc_room]
    clouds["rich_repeated_rooms"] = btc_room + [(x+30., y, z) for x, y, z in btc_room]
    hashes = {}
    for name, points in clouds.items():
        path = output / (name + ".pcd")
        write_cloud(path, points)
        hashes[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    labels = {"seed": seed, "input": "synthetic", "units": "m",
              "T_map_query": [[c, -s, 0., 2.], [s, c, 0., -1.],
                              [0., 0., 1., .4], [0., 0., 0., 1.]],
              "repeated_room_offsets_m": [0., 30.], "sha256": hashes}
    (output / "labels.json").write_text(json.dumps(labels, indent=2) + "\n")
    for name in clouds:
        (output / (name + ".pcd.yaml")).write_text(
            "units: m\nframe_id: map\nversion: synthetic-v1\n"
            "calibration_id: validation\ngravity: [0, 0, -9.81]\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=731)
    parser.add_argument("--verify-existing", action="store_true",
                        help="Verify an existing build fixture without overwriting it")
    args = parser.parse_args()
    if args.verify_existing and args.output.exists():
        with tempfile.TemporaryDirectory(prefix="sa-livo-fixture-check-") as temporary:
            expected = Path(temporary) / "expected"
            generate(expected, args.seed)
            def digest(directory):
                return {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in directory.iterdir() if p.is_file()}
            if digest(expected) != digest(args.output):
                raise SystemExit("Existing fixture differs; select a new output directory")
    else:
        generate(args.output, args.seed)
