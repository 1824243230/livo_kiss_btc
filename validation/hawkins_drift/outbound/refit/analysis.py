#!/usr/bin/python3
"""Compare fixed-state landmark re-fitting and changes in map-frame coordinates. No external references."""
import hashlib
import sys
from pathlib import Path
import re
import json
import yaml
import numpy as np
from scipy.spatial.transform import Rotation as R

work=Path(__file__).resolve().parent
old=work.parents[1]/'runs/main/mapping/C5'
test=work/sys.argv[1]
new=test/'mapping/C5'
for name,digest in json.loads((test/'seal.json').read_text()).items():
    assert hashlib.sha256((test/name).read_bytes()).hexdigest()==digest
lib=test.with_name(test.name[:-6])/'liboffline_mapping_core.so'
assert hashlib.sha256(lib.read_bytes()).hexdigest()==json.loads((test/'lib.json').read_text())['sha256']
for command in ('solve','verify'):
    assert json.loads((new/(command+'.command.json')).read_text())['exit']==0
doc=[yaml.safe_load((p/'mapping/offline_summary.yaml').read_text()) for p in (old,new)]
assert doc[0]['input_sha256']==doc[1]['input_sha256']
assert doc[0]['holdout']['sha256']==doc[1]['holdout']['sha256']
assert doc[0]['iterations'][0]['association_sha256']==doc[1]['iterations'][0]['association_sha256']
stamp=lambda p: np.loadtxt(p/'mapping/keyframes.csv',usecols=[0],delimiter=',',skiprows=1,dtype=np.int64)
stamps=stamp(old)
assert np.array_equal(stamps,stamp(new))
def load(folder):
    x=np.genfromtxt(folder/'mapping/keyframes.csv',delimiter=',',skip_header=1)
    return x[:,1:4],R.from_quat(x[:,4:8]),x[:,8:11],x[:,11:14],x[:,14:17]

A,B=load(old),load(new)
dist=lambda v: np.linalg.norm(v,axis=-1)
rms=lambda a: np.sqrt(np.mean(a**2))
p_change=dist(A[0]-B[0])
angle=np.rad2deg((A[1]*B[1].inv()).magnitude())
print('same timestamps',len(stamps),'same first associations',doc[0]['iterations'][0]['association_sha256'])
print('change in common map gauge, RMS/max/final m',rms(p_change),p_change.max(),p_change[-1])
print('change in common map gauge, RMS/max/final deg',rms(angle),angle.max(),angle[-1])
import csv
def metrics(folder):
    with open(folder/'mapping/holdout.csv') as stream:
        values={(row['scan_header_ns'],row['index']):float(row['residual_m']) for row in csv.DictReader(stream) if row['residual_m']}
    return values
common=set(metrics(old))&set(metrics(new))
for tag,folder,summary in zip(('original','conditional'),(old,new),doc):
    for i,item in enumerate(summary['iterations']):
        print(tag,i+1,'step',item['accepted_step'],'geometry rejected',item['geometry_rejected_steps'],'connected',item['cross_window_accepted'])
        print(tag,i+1,'costs',item['initial_cost_imu_plane_vision'],'->',item['final_cost_imu_plane_vision'])
        assert all(x<=y+1e-7 for x,y in zip(item['final_cost_imu_plane_vision'][1:],item['initial_cost_imu_plane_vision'][1:]))
    h=summary['holdout']
    assert h['passed'] and h['training_overlap']==0 and h['identity_valid']
    values=metrics(folder)
    assert len(values)==h['covered']
    print(tag,'held',h['points'],'covered',h['covered'],'overlap',h['training_overlap'],'rms',h['rmse_m'],'p95',h['p95_m'])
    joint=np.array([values[k] for k in sorted(common)])
    print(tag,'common',len(joint),'rms',rms(joint),'p95',np.percentile(joint,95))
