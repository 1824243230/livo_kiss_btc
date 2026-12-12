#!/usr/bin/python3
"""Cross-check data handoffs in the two sealed batches and the isolated replay."""
import sys,csv
from pathlib import Path
import numpy as np
sys.path.insert(0,'validation/hawkins_v2')
from run_comparison import read, digest, check_seal, verify_offline, TURN, TRIALS, version
from scipy.spatial.transform import Rotation

root=Path(__file__).resolve().parent
a,b=[Path(s).absolute() for s in sys.argv[1:]]
for run in a,b:
    check_seal(run)
    assert read(run/'protocol.json')['turn_ns']==TURN
p,q=[read(folder/'results.json') for folder in (a,b)]
assert read(b/'protocol.json')['base_seal']==digest(a/'seal.json')
assert read(b/'protocol.json')['program']==version()
assert read(b/'frozen.json')==read(a/'frozen.json')
assert all(len(p['maps'][g]['times'])==1275 and p['maps'][g]['times']==p['maps']['A']['times'] for g in p['maps'])
print('PASS input locks, source clocks, binaries, 1275 common timestamps')
def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))
manifest=read(a/'C/manifest.json')
assert manifest['sha256']==p['offline']['input_sha256']
assert manifest['sha256']['trajectory']==digest(a/'B/mapping/raw_trajectory.tum')
assert manifest['sha256']['observations']==digest(a/'B/mapping/observations.csv')
obs=rows(a/'B/mapping/observations.csv')
cover=rows(a/'C/mapping/coverage.csv')
assert len(obs)==len(cover)==1275
assert all(x['stamp_ns']==y['stamp_ns'] and x['admitted']==y['admitted']
           and (int(x['admitted']) or int(y['kept'])==0) for x,y in zip(obs,cover))
assert sum(not int(r['admitted']) for r in obs)==p['front']['B']['backend']['withheld_frames']==3
assert not any(x['loop_edges'] for x in p['offline']['iterations'])
assert all(t['budget_met'] for t in p['front'].values())
print('PASS front to submaps and offline solver, 3 restricted frames, 0 loops, 1x budgets')
ind=root/'separate_outbound'
assert read(ind/'manifest.json')['sha256']==manifest['sha256']
for stage in ('outbound','optimization'):
    text=(root/('final_'+stage+'.opens')).read_text()
    assert '/outbound.bag' in text
    for name in ['ground_truth','/return.bag','/livo.bag']+['/'+n+'.bag' for n in TRIALS]:
        assert name not in text
assert verify_offline(ind/'C/mapping',read(ind/'manifest.json'))['complete']
path='C/mapping/optimized_trajectory.tum'
x,y=[np.loadtxt(k/path) for k in [a,ind]]
assert np.array_equal(x[:,0],y[:,0])
dp=np.linalg.norm(x[:,1:4]-y[:,1:4],axis=1)
dr=(Rotation.from_quat(x[:,4:]).inv()*Rotation.from_quat(y[:,4:])).magnitude()
assert max(dp)<1e-7 and max(dr)<1e-7
def points(k):
    payload=(k/'C/mapping/optimized_map.pcd').read_bytes().split(b'DATA binary\n',1)[1]
    return np.frombuffer(payload,'<f4').reshape(-1,4)[:,:3].astype(float)
dx=np.linalg.norm(points(a)-points(ind),axis=1)
print('PASS isolated B and C, identical inputs. Independent solve max difference (m,rad)',max(dp),max(dr))
print('Rematerialized map points',len(dx),'XYZ changes',np.count_nonzero(dx),'max Euclidean change (m)',max(dx))
prior=a/'C/mapping/optimized_map.pcd'
identity=p['localization']['C']['map']
assert identity['pcd']==digest(prior)
for g in q['localization']:
    spec=read(b/g/'binding.json')
    assert spec['index_sha256']==q['index_sha256']==digest(b/'outbound.idx')
    assert spec['map']==identity and Path(spec['prior'])==prior
for record in [p,q]:
    for g,t in record['localization'].items():
        assert set(t['trials'])==set(TRIALS) and t['denominator']==4
        for z in t['trials'].values():
            assert z['capture']['complete'] and z['counts_match'] and not z['clock_error']
            assert not z['metrics']['false_fixes'] or z['metrics']['verdict']=='FAIL'
print('PASS frozen map to index to D, 16+12 trials, no substitution, scoring gates')
for g in q['loops']:
    assert digest(b/'L'/g/'mapping/raw_trajectory.tum')==q['loops']['off']['raw_sha256']
    if g=='off':
        continue
    m=q['loops'][g]['return_vs_outbound']
    z=read(b/'L'/g/'loop_score/queries.json')['return_vs_outbound']
    assert len(z)==len({x['query'] for x in z})==m['Q']
    assert sum(x['opportunity']=='P' for x in z)==m['P']
    assert sum(x['outcome']=='H' for x in z)==m['H']
    assert m['P']==m['H']+m['M']+m['V']
print('PASS five full-course controls, identical raw track, isolated from prior, distinct query counts')
print('Performance P0',p['performance_met'],'P1',q['performance_met'])
