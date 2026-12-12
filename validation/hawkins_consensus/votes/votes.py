import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path
import json,sys
for f in sorted(Path(sys.argv[1]).glob("*/verification.jsonl")):
 r=[json.loads(s) for s in f.open()]
 for search in [j for j in r if j['event']=='search']:
  c=np.array(search['candidates'])
  samples=[j for j in r if j['event']=='compare' and j['attempt']==search['attempt']]
  if not samples: continue
  t=np.array([j['stamp']-j['anchor_stamp'] for j in samples])
  dx=np.array([j['relative'][:3] for j in samples])
  print(f.parent.name,search['attempt'],len(c),len(samples),'t(min/max)',t[0],t[-1], 'range',dx.min(0),dx.max(0))
  assert all(np.allclose(c,np.array([p['pose'] for p in j['hypotheses']])) for j in samples)
  def load(field):return np.array([[p[field] for p in j['hypotheses']] for j in samples])
  s,b,u,d,o,e=map(load,('support','conflict','unknown','sectors','opposite_support','opposite_conflict'))
  ratio=lambda s,b:s/np.maximum(1,s+b)
  sr,orr=ratio(s,b),ratio(o,e)
  qualified=(s>=6)&(sr>=.75)&(d>=3)
  reverse=(e>=6)&(orr<=.40)&((sr-orr)>=.25)
  reject=(b>=6)&(sr<=.40)
  agg=ratio(s.sum(0),b.sum(0))
  opp=ratio(o.sum(0),e.sum(0))
  near=np.linalg.norm(c[:,None,:3]-c[None,:,:3],axis=-1)
  rot=np.degrees(2*np.arccos(np.clip(np.abs(c[:,3:]@c[:,3:].T),0,1)))
  close=(rot<5)&(near<.5)&(near>.00001)
  print('close',[(i,j,round(near[i,j],2),round(rot[i,j],2)) for i,j in zip(*np.triu(close).nonzero())])
  print('i   x  y  z yaw    support/conflict/unknown   ratio   opposite support/conflict ratio   qualified/reverse/both/self-conflicting    s-b  prefix1/2/5/10s ranking')
  def rank(score):return np.argsort(np.argsort(-score))+1
  rank_t=[rank((s-b)[t-t[0]<dt].sum(0)) for dt in [1,2,5,10]]
  for i in np.argsort(-(s-b).sum(0)):
   yaw=Rotation.from_quat(c[i,3:]).as_euler("zyx",degrees=True)[0]
   print('%2d %5.1f %4.1f %3.1f %4.0f  %4d %4d %4d %.2f   %4d %4d %.2f   %2d %2d %2d %2d   %4d   '%(i,*c[i,:3],yaw,s[:,i].sum(),b[:,i].sum(),u[:,i].sum(),agg[i],o[:,i].sum(),e[:,i].sum(),opp[i],qualified[:,i].sum(),reverse[:,i].sum(),(qualified&reverse)[:,i].sum(),reject[:,i].sum(),(s-b)[:,i].sum()),*(r[i] for r in rank_t))
