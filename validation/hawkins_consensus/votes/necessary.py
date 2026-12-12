from pathlib import Path
import numpy as np,json,sys
for f in sorted(Path(sys.argv[1]).glob("*/verification.jsonl")):
 r=[json.loads(s)for s in f.open()]
 for search in [x for x in r if x['event']=='search']:
  c=np.asarray(search['candidates'])
  samples=[j for j in r if j['event']=='compare' and j['attempt']==search['attempt']]
  if not samples:continue
  assert len({j['scan_id'] for j in samples})==len(samples)
  assert all(j['session']==search['session'] and j['epoch']==search['epoch'] for j in samples)
  assert all(np.allclose(c,np.asarray([h['pose'] for h in j['hypotheses']])) for j in samples)
  t=np.array([j['stamp']-j['anchor_stamp'] for j in samples])
  print(f.parent.name,search['attempt'],'seconds from anchor to second distinct scan')
  def load(field):return np.array([[p[field] for p in j['hypotheses']] for j in samples])
  s,b,u,d,o,e=map(load,('support','conflict','unknown','sectors','opposite_support','opposite_conflict'))
  ratio=lambda s,b:s/np.maximum(1,s+b)
  sr,orr=ratio(s,b),ratio(o,e)
  qualified=(s>=6)&(sr>=.75)&(d>=3)
  reverse=(e>=6)&(orr<=.40)&((sr-orr)>=.25)
  reject=(b>=6)&(sr<=.40)
  print('candidate IDs with >=2 strong scans; counts are necessary, not sufficient')
  for k in range(len(c)):
   jk=(s[:,k]>=6)&(d[:,k]>=3)
   op=reverse[:,k]&jk
   opponents=(reject & (sr[:,k,None]-sr>=.25) & jk[:,None])
   relaxed=reject & (sr[:,k,None]-sr>=.25) & (s[:,k,None]>=6)
   excluding=np.all(np.delete(relaxed.cumsum(axis=0),k,axis=1)>=2,axis=1)
   chosen=np.cumsum(qualified[:,k])>=2
   op_ok=np.cumsum(op)>=2
   eliminate=np.all(np.delete(opponents.cumsum(axis=0),k,axis=1)>=2,axis=1)
   def close_idx(x):
    nonzero=np.flatnonzero(x)
    return round(t[nonzero[0]],1) if len(nonzero) else '-'
   if chosen.any(): print(k, 'support',close_idx(chosen),'excludeReverse',close_idx(op_ok),'excludeAll',close_idx(eliminate),'possible',close_idx(chosen&op_ok&eliminate),'without sector gate for opponent votes',close_idx(chosen&op_ok&excluding))
