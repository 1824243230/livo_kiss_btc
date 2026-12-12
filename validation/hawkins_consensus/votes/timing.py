from pathlib import Path
import numpy as np,json,sys
for f in sorted(Path(sys.argv[1]).glob("*/verification.jsonl")):
 r=[json.loads(s)for s in f.open()]
 for search in [x for x in r if x['event']=='search']:
  c=np.asarray(search['candidates'])
  samples=[j for j in r if j['event']=='compare' and j['attempt']==search['attempt']]
  if not samples:continue
  t=np.array([j['stamp']-j['anchor_stamp'] for j in samples])
  print(f.parent.name,search['attempt'],'seconds from anchor, pos x/y, top few by sum(s-c), front #0 cumulative strict/live and opposite exclusions')
  def load(field):return np.array([[p[field] for p in j['hypotheses']] for j in samples])
  s,b,u,d,o,e=map(load,('support','conflict','unknown','sectors','opposite_support','opposite_conflict'))
  ratio=lambda s,b:s/np.maximum(1,s+b)
  sr,orr=ratio(s,b),ratio(o,e)
  qualified=(s>=6)&(sr>=.75)&(d>=3)
  reverse=(e>=6)&(orr<=.40)&((sr-orr)>=.25)
  reject=(b>=6)&(sr<=.40)
  for i,j in enumerate(samples):
   if i%4 and i+1<len(samples) and not qualified[i,0]:continue
   sl=slice(None,i+1)
   scored=(s-b)[sl].sum(0)
   order=np.argsort(-scored)[:3]
   lead=order[0]
   a=(s-b)[sl]
   al=ratio(s[sl].sum(0),b[sl].sum(0))
   ai=ratio(o[sl].sum(0),e[sl].sum(0))
   comp=np.delete(sorted(al),-1)
   ranks=np.delete(np.sum(a>a[:,0,None],axis=0),0)
   exposed = ((sr[sl,:,None]-sr[sl,None,:]>=.25)&((reject[sl])[:,None,:])&(s[sl,:,None]>=6)).sum(0)
   exposed = np.delete(exposed[0],0)
   print('%4.1f %5.1f %5.1f'%(t[i],*j['relative'][:2]),' '.join('%2d(%4d)'%(k,scored[k])for k in order),'#0 ratio %4.2f rev%.2f runner-up %.2f qual %d exRev %d exAll %d/%d max alt wins %d/%d currently %d/%d'%(al[0],ai[0],max(np.delete(al,0)),qualified[sl,0].sum(),reverse[sl,0].sum(),(exposed>=2).sum(),len(c)-1,max(ranks),i+1,int(qualified[i,0]),int(reverse[i,0])))
