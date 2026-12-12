from pathlib import Path
from collections import Counter
import json,sys,csv
for f in sorted((Path(sys.argv[1])/'localization').glob('*/*/localization/motion_239/capture.json')):
 p=f.parent
 rec=[json.loads(x) for x in (p/'events.jsonl').read_text().splitlines()]
 ps=[r for r in rec if r['kind']=='progress']
 tail=[r for r in ps if r['ns']>=1517157219794140100+274000000000]
 q=list(csv.DictReader((p/'sensor_queues.csv').open()))[-1]
 print(p.parents[2].name,p.parents[1].name,len(ps),sum(x['valid'] for x in ps),dict(Counter(x['state'] for x in tail)),'peak',q['lidar_peak'],q['imu_peak'],q['image_peak'],'evictions',q['lidar_drops'],q['imu_drops'],q['image_drops'])
root = Path(sys.argv[1])
held = {}
for k in ['C0','C4','C5']:
    path = root/'mapping'/k/('check' if k=='C0' else 'mapping')
    held[k] = {(a,b):float(d) for a,b,c,d in list(csv.reader((path/'holdout.csv').open()))[1:] if c}
    if k=='C0':
        continue
    common = sorted(set(held[k]).intersection(held['C0']))
    for label in ('C0',k):
        print('C0 vs',k,'shared holdout',len(common),label,
              'RMSE', (sum(held[label][i]**2 for i in common)/len(common))**.5)
    print(k,'observability modes by round, limited',
          Counter((r['round'],r['limited']) for r in csv.DictReader((path/'observability.csv').open())))
v = root.parent/'hawkins_p0_20261212_1446/C/mapping'
def tum(folder):
    return [line.split()[:4] for line in (folder/'optimized_trajectory.tum').read_text().splitlines()]
old, cur = tum(v),tum(root/'mapping/C0/mapping')
assert len(old)==len(cur)==1275 and all(a[0]==b[0] for a,b in zip(old,cur))
print('C0 max position diff vs C', max(sum((float(x)-float(y))**2 for x,y in zip(a[1:],b[1:]))**.5
                                      for a,b in zip(old,cur)))
for path in [v, root/'mapping/C0/mapping']:
    with (path/'optimized_map.pcd').open('rb') as f:
        for line in f:
            if line.startswith(b'POINTS '):
                print(path.name,line.decode().strip())
                break
d = Path(__file__).parent/'final'
a=list(csv.DictReader((d/'pnp.csv').open()))
b=list(csv.DictReader((d/'retrieval.csv').open()))
assert len(a)==len(b)==1600 and all(all(u[k]==v[k] for k in v) for u,v in zip(a,b))
print('two passes identical on 1600 frames, >=18 pairs, max inliers, max reprojection hits')
print([(k,sum(int(t[k+'_pairs'])>=18 for t in a),max(int(t[k+'_inliers']) for t in a),
        max(int(t[k+'_good']) for t in a)) for k in ('C','C5')])
