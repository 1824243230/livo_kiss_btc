#!/usr/bin/python3
"""Re-test the handoff between online admission, optimization and index generation."""
import csv
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,'validation/hawkins_v2')
from run_comparison import check_seal, digest, read, version, verify_offline
from score_runs import Reference, REFERENCE, associated, aligned

a,paired,final=map(lambda x:Path(x).absolute(),sys.argv[1:])
root=Path(__file__).resolve().parent
ind=root/'review_outbound'
check_seal(a)
check_seal(paired)
assert read(final/'protocol.json')['program']==version()
assert digest(final/'outbound.idx')==digest(paired/'outbound.idx')
print('PASS identical index, pre/post review',digest(final/'outbound.idx'))
for file in ('outbound','optimization'):
    text=(root/('review_'+file+'.opens')).read_text()
    assert '/outbound.bag' in text
    assert not any(s in text for s in ('ground_truth','/motion_','/static_0.bag','/return.bag','/livo.bag'))
def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))
for group in ('A','B'):
    folder=ind/group/'mapping'
    assert digest(folder/'raw_trajectory.tum')==digest(a/group/'mapping/raw_trajectory.tum')
    events=rows(folder/'observations.csv')
    backend=read(folder/'backend_summary.json')
    received=sum(int(x['admitted']) for x in events)
    assert received==backend['frames']-backend['withheld_frames']-backend['skipped_frames']
    missing=rows(folder/'rejected_observations.csv')
    assert all(int(x['stamp_ns'])<int(events[0]['stamp_ns']) for x in missing)
    print('PASS',group,'trajectory identical, backend admission',received,'initial exclusions',len(missing))
m=read(ind/'manifest.json')
assert m['sha256']==read(a/'C/manifest.json')['sha256']
orig=a/'C/mapping'
new=ind/'C/mapping'
info=verify_offline(new,m)
assert info['complete'] and digest(orig/'scan_coverage.csv')==digest(new/'scan_coverage.csv')
before,after=rows(orig/'coverage.csv'),rows(new/'coverage.csv')
assert len(before)==len(after)==1275
moved=[]
for i,(x,y) in enumerate(zip(before,after)):
    if x!=y:
        assert x['admitted']==y['admitted']=='1'
        delta=int(y['kept'])-int(x['kept'])
        assert dict(x,kept=y['kept'])==y
        moved.append((i,delta))
assert moved==[(55,-1),(56,1)]
print('PASS corrected boundary ownership',moved,'per-scan coverage unchanged')
gt=Reference(REFERENCE)
x,y=[np.loadtxt(d/'optimized_trajectory.tum') for d in (orig,new)]
assert np.array_equal(x[:,0],y[:,0])
distance=np.linalg.norm(x[:,1:4]-y[:,1:4],axis=1)
assert distance.max()<1e-7
fit=aligned(*associated(new/'optimized_trajectory.tum',gt))
expected=read(a/'results.json')['maps']['C']['fit']
for key in ('translation_m','rotation_deg'):
    for metric in ('rmse','p95','max'):
        assert abs(fit[key][metric]-expected[key][metric])<1e-7
print('PASS recalculated C RMSE/P95',fit['translation_m']['rmse'],fit['translation_m']['p95'],
      'maximum position difference',distance.max())
def xyz(folder):
    blob=(folder/'optimized_map.pcd').read_bytes().split(b'DATA binary\n',1)[1]
    return np.frombuffer(blob,'<f4').reshape(-1,4)[:,:3].astype(float)
dx=np.linalg.norm(xyz(orig)-xyz(new),axis=1)
print('Repeat C, points changed',np.count_nonzero(dx),'of',len(dx),'maximum xyz difference',dx.max())
print('PASS no forbidden bag or truth paths in open/openat traces. Original P0 and P1 remain sealed.')
