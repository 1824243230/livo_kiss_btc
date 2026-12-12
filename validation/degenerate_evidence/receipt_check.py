from pathlib import Path
import audit_sensor_input as sensor
import json,sys
from collections import Counter
r=Path(sys.argv[1])
files=sorted(r.glob('localization/*/*/localization/*/launch.log'))
mismatch=0
for path in files:
 obs=sensor.read_observer(path.parent/'events.jsonl')
 data,cam=sensor.read_mapper(path)
 if obs==data and not cam['queue_evictions']:continue
 mismatch+=1
 print(path.relative_to(r),cam)
 for k in obs:
  if obs[k]!=data[k]:print(k,obs[k],data[k])
 if obs['camera']['count']!=data['camera']['count']+2:continue
 rows=list(map(json.loads,(path.parent/'events.jsonl').open()))
 images=[z for z in rows if z['kind']=='image']
 states=[z for z in rows if z['kind']=='progress']
 print('max wall gap',max((b['wall']-a['wall'],a['wall'],a['state'],(b['ns']-a['ns'])/1e9) for a,b in zip(states,states[1:])))
 print('max image receipt gap',max((b['wall']-a['wall'],a['wall']) for a,b in zip(images,images[1:])))
 print('max images in .2 seconds', max(sum(0<=b['wall']-a['wall']<=.2 for b in images) for a in images))
 N=len(images); target=data['camera']['stamp_hash']; M=2**64; P=1099511628211; rev=pow(P,-1,M)
 after=[target]*(N+1)
 for i in reversed(range(N)):after[i]=(after[i+1]*rev%M)^images[i]['ns']
 h0=14695981039346656037
 for i in range(N):
  h=h0
  for j in range(i+1,N):
   if h==after[j+1]:print('consistent with omitted image indices',i,j,images[i],images[j])
   h=((h^images[j]['ns'])*P)%M
  h0=((h0^images[i]['ns'])*P)%M
print('checked',len(files),'mismatch',mismatch)
assert len(files)==36 and not mismatch
