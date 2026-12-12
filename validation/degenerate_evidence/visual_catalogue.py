"""Post-run read-only diagnostic. Count the input to independentVisual's ORB stage."""
from pathlib import Path
from collections import Counter, defaultdict
from math import dist
import hashlib
import json
import struct
import sys

catalogues = {}
for name in ('C','C5'):
    data = Path(sys.argv[1])/'localization'/name/'assets'
    path = data/'outbound.rays'
    binding = json.loads((data/'binding.json').read_text())
    assert hashlib.sha256(path.read_bytes()).hexdigest()==binding['sha256']['evidence']
    with path.open('rb') as f:
        assert f.readline().startswith(b'SALIVO/RAY/ORB/1 ')
        nr, nv = struct.unpack('<QQ',f.read(16))
        f.seek(nr*40,1)
        records = defaultdict(list)
        for _ in range(nv):
            row = struct.unpack('<QQ6d32s',f.read(96))
            records[row[1]].append((row[0],row[2:5],row[5:8],row[8]))
        assert not f.read(1)
    usable = []
    catalogue = []
    points = []
    for key, track in records.items():
        frame, p, cam, _ = track[0]
        if any(fr!=frame and dist(cam,c)>=.10 and dist(p,pt)<=.12 for fr,pt,c,_ in track):
            points.append(p)
            usable.extend(x for x in track if dist(p,x[1])<=.12)
            catalogue.extend((key,x[1],x[3]) for x in track if dist(p,x[1])<=.12)
    catalogues[name] = sorted(catalogue,key=lambda record:record[0])
    print(name, 'rays',nr,'views',nv,'tracks',len(records),
          'eligible tracks',len(points),'usable descriptors',len(usable),
          'distinct descriptors',len({x[-1] for x in usable}),'eligible frames',len({x[0] for x in usable}))
    print('observations per landmark',Counter(map(len,records.values())))
    if points:
        counts = sorted(sum(dist(p,q)<=10 for q in points) for p in points)
        print('eligible tracks within 10 m of each eligible point','median',counts[len(counts)//2],
              'max',counts[-1])
