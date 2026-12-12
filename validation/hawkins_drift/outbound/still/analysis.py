#!/usr/bin/python3
"""Compare stationary consistency and changes in map-frame coordinates. No external references."""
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
runs=sorted(set(tuple(int(n) for n in r) for r in re.findall(r'stationary-keyframes (\d+)\.\.(\d+)',(new/'solve.log').read_text())))
summary=np.load(work/'imu-check.npz')
t0,imu=summary['t0'],summary['imu']
assert np.all(np.diff(imu[:,0])>0)
steps=re.findall(r'stationary_cost ([\d.]+) -> ([\d.]+)',(new/'solve.log').read_text())
for (before,after),entry in zip(steps,doc[1]['iterations']):
    print('stationary prior cost',before,'->',after,'step',entry['accepted_step'])
    assert float(after)<=float(before)
print('root t',(stamps[0]-t0)*1e-9,'speed',dist(A[2][0]))
for i,k in runs:
    print('stationary keyframes',i,k,'times',(stamps[i]-t0)*1e-9,(stamps[k]-t0)*1e-9)
    mask=(imu[:,0]>=stamps[i]-t0)&(imu[:,0]<stamps[k]-t0)
    sample=imu[mask,1:4]
    if not len(sample):continue
    assert abs(len(sample)-(stamps[k]-stamps[i])*2e-7)<5
    print('mean measured gyro mrad/s',sample.mean(axis=0)*1e3)
    for label,src in [('base',A),('stationary',B)]:
        s=slice(i,k+1)
        p,q,v,bg,ba=(x[s] for x in src)
        print(label,'rms speed m/s',rms(dist(v)),'rms position m',rms(dist(p-p.mean(axis=0))),
               'orientation span deg',np.rad2deg((q*q[0].inv()).magnitude().max()),
               'gyro consistency mrad/s',(bg.mean(axis=0)-sample.mean(axis=0))*1e3)
print('IMU agreement is an in-sample diagnostic. Only LiDAR holdout is withheld.')
for label,d in zip(('base','stationary'),doc):
    h=d['holdout']
    assert h['training_overlap']==0 and h['passed'] and h['identity_valid']
    print(label,'held',h['points'],'covered',h['covered'],'overlap',h['training_overlap'],'rms',h['rmse_m'],'p95',h['p95_m'])
import csv
def round1(directory):
    with (directory/'mapping/observability.csv').open() as stream:
        for r in csv.DictReader(stream):
            if r['round']=='1':yield r
old_windows=list(round1(old))
new_windows=list(round1(new))
assert len(old_windows)==len(new_windows)
changed=set()
for row,record in zip(old_windows,new_windows):
    for key in ('begin_ns','end_ns','mode','measured','trace_inertial','trace_plane','trace_visual'):
        assert row[key]==record[key],key
    if row['trace_prior']!=record['trace_prior']:
        changed.add(row['begin_ns'])
print('identical round1 measurement entries',len(old_windows),'windows with prior changed',len(changed))
assert changed if runs else not changed
