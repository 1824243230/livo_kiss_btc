"""Outbound-only geometric capacity of the existing second pass. No image synthesis."""
from pathlib import Path
import sys
import struct
import json
import hashlib
import cv2
import numpy as np
from check_geometry import load

root=Path(sys.argv[1])
assets=root/'localization/C5/assets'
binding=json.loads((assets/'binding.json').read_text())
path=assets/'outbound.rays'
assert hashlib.sha256(path.read_bytes()).hexdigest()==binding['sha256']['evidence']
poses,focal,principal,_=load(root/'mapping/C5/mapping')
with path.open('rb') as f:
    assert f.readline().startswith(b'SALIVO/RAY/ORB/3 ')
    nr,nv=struct.unpack('<QQ',f.read(16))
    h,w=struct.unpack('<II',f.read(8))
    f.seek(h*w+nr*40,1)
    raw=np.fromfile(f,dtype=[('id','<u8',2),('p','<f8',3),('c','<f8',3),('d','u1',32)])
    assert len(raw)==nv
xyz,centers=raw['p'],raw['c']
mask=cv2.imread('validation/hawkins_v2/input/valid_mask.png',0)
assert mask.shape==(h,w)
for reverse in [False, True]:
    samples=[]
    for R,t in poses.values():
        origin=-R.T@t
        yaw=np.diag([-1.,-1.,1.]) if reverse else np.eye(3)
        q=(xyz-origin)@yaw@R.T
        z=q[:,2]
        uv=q[:,:2]/np.maximum(z[:,None],.1)*focal+principal
        x,y=uv.astype(int).T
        ids=np.where((z>=.4)&(z<=35.)&(uv>=1.).all(axis=1)&(uv<[w-1,h-1]).all(axis=1))[0]
        ids=ids[mask[y[ids],x[ids]]!=0]
        before=len(np.unique(np.floor(xyz[ids]/.12),axis=0))
        ids=ids[((xyz[ids]-centers[ids])*(xyz[ids]-origin)).sum(axis=1)>0]
        vox=len(np.unique(np.floor(xyz[ids]/.12),axis=0))
        grid=len(set(zip(4*x[ids]//w,3*y[ids]//h)))
        samples.append((before,vox,grid))
    data=np.array(samples)
    print('reverse',reverse,'keyframes',len(samples),'before >=18',sum(data[:,0]>=18),
          'after >=18',sum(data[:,1]>=18),'and >=6 cells',sum((data[:,1]>=18)&(data[:,2]>=6)),
          'median counts',np.median(data,axis=0))
