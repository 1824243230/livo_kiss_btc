"""Independent per-image verification on a frozen map. No reference trajectory."""
import csv
import ctypes
import hashlib
import json
from pathlib import Path
import struct
import os
import sys
from collections import defaultdict

import numpy as np
import rosbag
sys.path.insert(0, '/usr/lib/python3/dist-packages')
import cv2
from check_geometry import load, report, a_rows, cKDTree, outbound_poses

assert cv2.__version__ == '4.2.0'
cv2.setNumThreads(1)
matcher=cv2.BFMatcher(cv2.NORM_HAMMING)
orb=cv2.ORB_create(1200,fastThreshold=10)


def camera_points(mask, camera, origin, xyz, centers):
    rotation,shift = camera
    q=xyz @ rotation.T+shift
    z=q[:,2]
    projected=q[:,:2]/np.maximum(z[:,None],.1)*focal+principal
    front=(z>=.4)&(z<=35.)&(((xyz-centers)*(xyz-origin)).sum(axis=1)>0)
    front&=(projected>=1.).all(axis=1)&(projected<(np.array(mask.shape[::-1])-1)).all(axis=1)
    x,y=projected.astype(int).T
    depth=defaultdict(lambda:float('inf'))
    passing=[]
    for i in np.nonzero(front)[0]:
        if not mask[y[i],x[i]]:continue
        key=(y[i]//8,x[i]//8)
        depth[key]=min(depth[key],z[i])
        passing.append((i,key))
    return [i for i,key in passing if z[i]<=depth[key]+.35]


def solve(keep,features,pixels):
    occupied=set()
    chosen=[]
    for j in keep:
        cell=tuple(np.floor(xyz[j]/.12).astype(int))
        if cell in occupied:continue
        occupied.add(cell)
        chosen.append(j)
    if len(chosen)<18:return [0,0,0,0],None,[]
    desc=database[chosen]
    reverse=matcher.match(desc,features)
    mutual=[a for a,b in matcher.knnMatch(features,desc,k=2)
            if a.distance<.75*b.distance and reverse[a.trainIdx].trainIdx==a.queryIdx]
    empty=[len(mutual),0,0,0]
    if len(mutual)<18:return empty,None,[]
    obj=np.array([xyz[chosen[a.trainIdx]] for a in mutual])
    uv=np.array([pixels[a.queryIdx].pt for a in mutual])
    normalized=(uv-principal)/focal
    ok,rv,tv,inds=cv2.solvePnPRansac(obj,normalized,np.eye(3),None,iterationsCount=150,
        reprojectionError=3/max(focal),confidence=.999,flags=cv2.SOLVEPNP_EPNP)
    if not ok or inds is None:return empty,None,[]
    R=cv2.Rodrigues(rv)[0]
    t=tv.ravel()
    ii=inds.ravel()
    transformed=obj[ii] @ R.T+t
    reproj=transformed[:,:2]/transformed[:,2:]*focal+principal
    err=np.linalg.norm(uv[ii]-reproj,axis=1)
    valid=(transformed[:,2]>0)&(err<=3.)
    unique=set()
    for j,i in enumerate(ii):
        if not valid[j]:continue
        key=tuple(map(round,uv[i]))
        if key in unique:valid[j]=False
        unique.add(key)
    cells={int(x/160)+4*int(y/160) for x,y in uv[ii[valid]]}
    result=[len(mutual),len(ii),int(sum(valid)),len(cells)]
    if sum(valid)<18 or len(cells)<6:return result,None,[]
    return result,(R,t),err[valid].tolist()


def quality(frame,stamp,is_outbound):
    global xyz
    pixels,features=orb.detectAndCompute(frame,mask)
    n_virtual=adapter.virtual_features(width,height,frame.ctypes.data,mask.ctypes.data,
        focal.ctypes.data,principal.ctypes.data,len(augmented),augment_xy.ctypes.data,augmented.ctypes.data)
    assert 0<=n_virtual<=len(augmented)
    pixels=list(pixels)+[cv2.KeyPoint(float(x),float(y),31.) for x,y in augment_xy[:n_virtual]]
    features=augmented[:n_virtual] if features is None else np.vstack((features,augmented[:n_virtual]))
    if is_outbound and stamp in observations:
        R,t=poses[corrected[stamp]]
        desc_indices=defaultdict(list)
        for j,desc in enumerate(features):desc_indices[desc.tobytes()].append(j)
        for position,center,desc in observations.pop(stamp):
            x=R@position+t
            assert x[2]>=.6 and x[2]<30. and np.linalg.norm(-R.T@t-center)<1e-4
            expected=x[:2]/x[2]*focal+principal
            error=min(np.linalg.norm(expected-pixels[j].pt) for j in desc_indices[desc])
            assert error<=2.00001
            projection_errors.append(error)
    counts=[0]*11+["",""]
    if features is None or len(features)<18:return counts
    n=adapter.get_candidates(len(features),features.ctypes.data,capacity,
                             candidates.ctypes.data,database.ctypes.data)
    assert 0<=n<=capacity
    xyz=candidates[:n,:3]
    counts[:2]=[len(features),n]
    first,pose,_=solve(range(n),features,pixels)
    counts[2:6]=first
    if pose is not None:
        origin=-pose[0].T@pose[1]
        visible=camera_points(mask,pose,origin,xyz,candidates[:n,3:])
        second,fit,errors=solve(visible,features,pixels)
        counts[6:10]=second
        if fit is not None:
            delta=fit[0]@pose[0].T
            new_origin=-fit[0].T@fit[1]
            angle=np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2,-1,1)))
            counts[10]=int(np.linalg.norm(new_origin-origin)<=.30 and angle<=4.)
            if counts[10]:
                pnp_errors.extend(errors)
                if is_outbound:
                    # Score after retrieval. Neither keyframes nor the frozen
                    # trajectory are passed to candidate selection or PnP.
                    expected,shift=outbound[stamp]
                    counts[11]=np.linalg.norm(new_origin+expected.T@shift)
                    relative=fit[0]@expected.T
                    counts[12]=np.degrees(np.arccos(np.clip((np.trace(relative)-1)/2,-1,1)))
    return counts


# Usage: check_pnp.py RUN /tmp/catalogue.so OUTPUT.csv outbound [static_0 ...]
folder=Path(sys.argv[1])
mapping=folder/'mapping/C5/mapping'
probe=os.environ.get('OUTBOUND_PROBE_ASSETS')
assets=Path(probe) if probe else folder/'localization/C5/assets'
path=assets/'outbound.rays'
if probe:
    if any(t not in ('outbound','outbound_nonkey') for t in sys.argv[4:]):
        # A query-only diagnostic may use just the exact library and evidence
        # already recorded by the completed outbound-only probe.
        log=(Path(__file__).parent/'probe-outbound.log').read_text()
        assert 'outbound_nonkey images' in log
        assert ('SHA256 '+hashlib.sha256(path.read_bytes()).hexdigest()) in log
        assert ('SHA256 '+hashlib.sha256(Path('devel/lib/liblocalization.so').read_bytes()).hexdigest()) in log
    print('Diagnostic-only outbound catalogue, not a registered run')
    binding={'sha256':{'evidence':hashlib.sha256(path.read_bytes()).hexdigest()},
             'identity':{'calibration_id':'hawkins_vlp16_mei'}}
else:
    binding=json.loads((assets/'binding.json').read_text())
assert hashlib.sha256(path.read_bytes()).hexdigest()==binding['sha256']['evidence']
adapter=ctypes.CDLL(sys.argv[2])
allowed={Path('devel/lib/liblocalization.so').resolve()}
loaded={Path(line.split()[-1]).resolve() for line in Path('/proc/self/maps').read_text().splitlines()
        if 'liblocalization.so' in line}
assert len(loaded)==1 and loaded<=allowed,loaded
library=next(iter(loaded))
sha=hashlib.sha256(library.read_bytes()).hexdigest()
if not probe:
    runtime=json.loads((folder/'localization/runtime.json').read_text())
    assert sha==runtime['sha256']['devel/lib/liblocalization.so']
print('runtime',library,'SHA256',sha)
print('evidence',path,'SHA256',binding['sha256']['evidence'])
adapter.virtual_features.argtypes=[ctypes.c_int,ctypes.c_int]+[ctypes.c_void_p]*4+[ctypes.c_int,ctypes.c_void_p,ctypes.c_void_p]
augmented=np.empty((2048,32),np.uint8)
augment_xy=np.empty((2048,2),np.float32)
adapter.open_catalogue.argtypes=[ctypes.c_char_p]*5
adapter.get_candidates.argtypes=[ctypes.c_int,ctypes.c_void_p,ctypes.c_int,ctypes.c_void_p,ctypes.c_void_p]
total=adapter.open_catalogue(*(str(a).encode() for a in (mapping/'optimized_map.pcd',assets/'outbound.idx',
           path,binding['sha256']['evidence'],binding['identity']['calibration_id'])))
assert total>0
poses,focal,principal,kd=load(mapping)
outbound=outbound_poses(mapping)
src=Path('validation/hawkins_v2/input')
corrected={int(row['header_ns']):int(row['stamp_ns']) for row in
           a_rows(Path('validation/hawkins_p0_20261212_1446/B/mapping/observations.csv')) if row['admitted']=='1'}
observations=defaultdict(list)
points=[]
with path.open('rb') as f:
    assert f.readline().startswith(b'SALIVO/RAY/ORB/3 ')
    nr,nv=struct.unpack('<QQ',f.read(16))
    height,width=struct.unpack('<II',f.read(8))
    assert (height,width)==(480,640) and nv==total
    mask=np.frombuffer(f.read(height*width),np.uint8).reshape(height,width)
    mask=cv2.bitwise_and(mask,cv2.imread(str(src/'valid_mask.png'),0))
    rays=np.fromfile(f,dtype=np.dtype([('id','<u8',2),('o','<f4',3),('p','<f4',3)]),count=nr)
    near=np.linalg.norm(rays['p']-rays['o'],axis=1)<30
    kd_near=cKDTree(rays['p'][near])
    for i in range(nv):
        im,key,*rest=struct.unpack('<QQ6d32s',f.read(96))
        assert key==i//2
        p=np.array(rest[:3])
        observations[im].append((p,np.array(rest[3:6]),rest[6]))
        if i%2==0:points.append(p)
        else:assert np.array_equal(points[-1],p)
    assert not f.read(1)
nearest=kd_near.query(points)[0]
assert max(nearest)<=.20001
report(nearest,'near-field LiDAR endpoint distance [m]')
print('OpenCV',cv2.__version__,'observations',total,'source frames',len(observations),flush=True)
capacity=320
database=np.empty((capacity,32),np.uint8)
candidates=np.empty((capacity,6),np.float64)
projection_errors=[]
with Path(sys.argv[3]).open('x') as handle:
    writer=csv.writer(handle)
    writer.writerow(['bag','header_ns','features','tracks','pairs','ransac','valid','cells',
                     'visible_pairs','second_ransac','second_valid','second_cells','consistent',
                     'outbound_camera_position_delta_m','outbound_camera_rotation_delta_deg'])
    for trial in sys.argv[4:]:
        pnp_errors=[]
        rows=[]
        bagname='outbound' if trial=='outbound_nonkey' else trial
        with rosbag.Bag(str(src/(bagname+'.bag'))) as bag:
            for _,msg,_ in bag.read_messages(topics=['/camera_1/image_rect']):
                stamp=msg.header.stamp.to_nsec()
                if trial=='outbound' and stamp not in observations:continue
                if trial=='outbound_nonkey' and (stamp not in corrected or corrected[stamp] in poses):continue
                assert msg.encoding=='bgr8' and msg.step==msg.width*3
                frame=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.width,3)
                result=quality(frame,stamp,bagname=='outbound')
                writer.writerow([trial,stamp,*result])
                rows.append(result)
        if trial=='outbound':
            assert not observations and len(projection_errors)==total
            report(projection_errors,'outbound matched ORB keypoint error [px]')
        a=np.asarray([row[:11] for row in rows],dtype=int)
        if bagname=='outbound' and any(a[:,10]):
            checked=np.array([row[11:] for row in rows if row[10]])
            report(checked[:,0],'vs. frozen camera translation [m]')
            report(checked[:,1],'vs. frozen camera rotation [deg]')
            print(trial,'within .5 m/5 deg of frozen camera',sum((checked[:,0]<=.5)&(checked[:,1]<=5.)))
        print(trial,'images',len(a),'pairs>=18',sum(a[:,2]>=18),'max valid',max(a[:,4]),
              'pass first',sum((a[:,4]>=18)&(a[:,5]>=6)),'pass visibility PnP',sum(a[:,10]),flush=True)
        if pnp_errors:report(pnp_errors,'inlier reprojection [px]')
