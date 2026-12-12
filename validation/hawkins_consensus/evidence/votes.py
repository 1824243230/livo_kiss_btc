"""No labels, pooled diagnostics of input, threshold sequence and window constraints."""
import json,sys,collections,itertools,pathlib,numpy as np
for path in sorted(pathlib.Path(sys.argv[1]).glob('*/verification.jsonl')):
 for key,part in itertools.groupby((r for r in map(json.loads,path.open()) if r['event']=='compare'),lambda x:x['attempt']):
    rows=list(part); labels=[r['hypotheses'] for r in rows]
    if not labels or not labels[0]:continue
    n=np.array([len(b) for b in labels]);assert n.min()==n.max()
    def array(fn,dtype=float):return np.array([[fn(o) for o in row]for row in labels],dtype)
    def pr(title,x):
        print(title,'min/median/max',np.round(np.percentile(x,[0,50,100]),3))
    print(path.parent.name,key,'comparison x candidates',len(rows),len(labels[0]))
    pr('motion relative norm', [np.linalg.norm(r['relative'][:3]) for r in rows])
    pr('time lag from search anchor',[r['stamp']-r['anchor_stamp'] for r in rows])
    pr('source count',[len(r['sources']) for r in rows])
    far=array(lambda h:sum(sum(b[k] for k in ('point_unknown','point_support','point_conflict')) for b in h['bands']))
    print('no far scans',sum(far[:,0]==0)); pr('far count',far[:,0])
    support=array(lambda h:h['support']);conflict=array(lambda h:h['conflict']);unknown=array(lambda h:h['unknown'])
    opp=array(lambda h:h['opposite_support']);oppc=array(lambda h:h['opposite_conflict'])
    pos=support/np.maximum(1,support+conflict)
    neg=opp/np.maximum(1,opp+oppc)
    sec=array(lambda h:h['sectors'])
    good=(pos>=.75)&(support>=6)&(sec>=3)
    rev=(oppc>=6)&(neg<=.4)&(pos-neg>=.25)
    evil=(pos<=.40)&(conflict>=6)
    print('support/conflict/unknown across all cells',support.sum(),conflict.sum(),unknown.sum())
    print('live count, live elevations, live & reverse:',good.sum(),good.any(axis=1).sum(),(good&rev).sum())
    print('never excluded, never support, ever positive reverse',(~evil.any(axis=0)).sum(),(~good.any(axis=0)).sum(),(good&rev).any(axis=0).sum())
    print('exclude all others in single view?',sum(evil.sum(axis=1)>=n-1))
    viable=np.array([(good[:,i]&rev[:,i]).sum()>=2 and evil[:,np.arange(n.max())!=i].any(axis=0).all() for i in range(n.max())]);print('temporal necessary superset ignoring planarity count',viable.sum())
    print('support-max lead and reverse feasible count',sum(((pos>=.75)&(support>=6)&rev).any(axis=1)))
    print('')
