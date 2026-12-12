"""Outbound-only counterfactual: rotate each actual camera 180° in yaw.

Compare the original side test and the production supplemental test on the
same keyframes. This is geometric capacity, not a descriptor match or pose.
"""
import argparse
import csv
import ctypes
import hashlib
import json
from pathlib import Path
import struct

import cv2
import numpy as np
from check_geometry import load
from surface_gate_v4 import supplemental


def spatial_counts(ids):
    bins=np.floor(xyz[ids]/.12).astype(int)
    vox=len(np.unique(bins,axis=0))
    cells=len(set(zip(4*x[ids]//width,3*y[ids]//height)))
    return vox,cells


def z_buffer(ids):
    # Same 8px z buffer and unique map voxels as the visibility solve.
    cols=(width+7)//8
    cell=(y[ids]//8)*cols+x[ids]//8
    depth=np.full(cols*((height+7)//8),np.inf)
    np.minimum.at(depth,cell,z[ids])
    keep=ids[z[ids]<=depth[cell]+.35]
    _,first=np.unique(np.floor(xyz[keep]/.12),axis=0,return_index=True)
    return keep[first]


def summary(rows,method,column):
    data=np.asarray(rows)[:,column:column+2]
    print(method,'>=18',int(sum(data[:,0]>=18)),'and >=6 cells',
          int(sum((data[:,0]>=18)&(data[:,1]>=6))),'medians',np.median(data,axis=0),flush=True)


parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('root',type=Path)
parser.add_argument('adapter',help='compiled catalogue_v4.so path or "baseline"')
parser.add_argument('output',type=Path)
args=parser.parse_args()
assets=args.root/'localization/C5/assets'
mapping=args.root/'mapping/C5/mapping'
binding=json.loads((assets/'binding.json').read_text())
path=assets/'outbound.rays'
digest=hashlib.sha256(path.read_bytes()).hexdigest()
assert digest==binding['sha256']['evidence']
print('frozen evidence',path,digest,flush=True)
poses,focal,principal,_=load(mapping)
with path.open('rb') as f:
    assert f.readline().startswith(b'SALIVO/RAY/ORB/3 ')
    nr,nv=struct.unpack('<QQ',f.read(16))
    height,width=struct.unpack('<II',f.read(8))
    f.seek(height*width+nr*40,1)
    rows=np.fromfile(f,dtype=[('id','<u8',2),('p','<f8',3),('c','<f8',3),('d','u1',32)])
    assert len(rows)==nv
xyz,centers=rows['p'],rows['c']
mask=cv2.imread('validation/hawkins_v2/input/valid_mask.png',0)
assert mask.shape==(height,width)
adapter=None
if args.adapter!='baseline':
    adapter=ctypes.CDLL(args.adapter)
    library=Path('devel/lib/liblocalization.so').resolve()
    loaded={Path(line.split()[-1]).resolve() for line in Path('/proc/self/maps').read_text().splitlines()
            if 'liblocalization.so' in line}
    assert loaded=={library}
    print('new visibility library',library,hashlib.sha256(library.read_bytes()).hexdigest(),flush=True)
    adapter.open_catalogue.argtypes=[ctypes.c_char_p]*5
    count=adapter.open_catalogue(*(str(x).encode() for x in (mapping/'optimized_map.pcd',
             assets/'outbound.idx',path,digest,binding['identity']['calibration_id'])))
    assert count==nv

with args.output.open('x') as out:
    writer=csv.writer(out)
    writer.writerow(['reverse','stamp_ns','before_voxels','old_voxels','old_cells',
                     'new_voxels','new_cells','old_z_voxels','old_z_cells',
                     'new_z_voxels','new_z_cells','checked','admitted'])
    for reverse in (False,True):
        samples=[]
        for stamp,(R,t) in poses.items():
            origin=-R.T@t
            yaw=np.diag([-1.,-1.,1.]) if reverse else np.eye(3)
            q=(xyz-origin)@yaw@R.T
            z=q[:,2]
            uv=q[:,:2]/np.maximum(z[:,None],.1)*focal+principal
            x,y=uv.astype(int).T
            ids=np.where((z>=.4)&(z<=35.)&(uv>=1.).all(axis=1)&(uv<[width-1,height-1]).all(axis=1))[0]
            ids=ids[mask[y[ids],x[ids]]!=0]
            before,_=spatial_counts(ids)
            positive=((xyz[ids]-centers[ids])*(xyz[ids]-origin)).sum(axis=1)>0
            old=ids[positive]
            other=ids[~positive]
            keep=positive.copy()
            if adapter is not None:
                keep[~positive]=supplemental(adapter,xyz[other],centers[other],origin)
            new=ids[keep]
            result=[before,*spatial_counts(old),*spatial_counts(new),
                    *spatial_counts(z_buffer(old)),*spatial_counts(z_buffer(new)),
                    len(other),len(new)-len(old)]
            assert result[1]<=result[3] and result[2]<=result[4]
            samples.append(result)
            writer.writerow([int(reverse),stamp,*result])
        data=np.asarray(samples)
        print('reverse',reverse,'keyframes',len(samples),'before >=18',sum(data[:,0]>=18),
              'supplemental rows',data[:,-1].sum(),'of',data[:,-2].sum(),flush=True)
        summary(samples,'positive dot',1)
        summary(samples,'with same-side support',3)
        summary(samples,'positive dot + z-buffer',5)
        summary(samples,'same-side + z-buffer',7)
