"""Inspect raw range bands every 20 scans. This is independent of pose acceptance."""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

from clouds import cloud, plane
import rosbag
bag=sys.argv[1]
q,_r=cloud(Path(sys.argv[2]))
def stats(data,beg,end):
    d=np.linalg.norm(data,axis=1)
    idx=(d>beg)&(d<=end)
    sub=data[idx]
    if len(sub)<12:
        return len(sub),0,0,0,0
    n,g=plane(data)
    w=g&(np.abs(n[:,2])<.45)
    theta=np.rad2deg(np.arctan2(n[w,1],n[w,0]))%180
    bins=np.histogram(theta,bins=np.arange(181))[0]
    peak=np.argmax(bins)
    U=R.from_euler('z',90.-peak-.5,degrees=True)
    a=U.apply(data);b=U.apply(n)
    return len(sub),np.sum(w&idx),np.sum(w&idx&(np.abs(b[:,0])>.93)),np.sum((abs(a[:,1])>2.)&idx),np.round(np.max(np.abs(a[idx,1])),1)
with rosbag.Bag(bag) as b:
    start=b.get_start_time()
    for i,(topic,m,s) in enumerate(b.read_messages(topics=['/velodyne_points'])):
        if i>0 and i%20:continue
        data=np.ndarray(shape=(m.width*m.height,3),dtype='<f4',buffer=m.data,strides=(m.point_step,4))
        data=data[np.isfinite(data).all(axis=1)]
        data=_r.apply(data)
        data=data[(np.linalg.norm(data,axis=1)>1.)]
        data=data[np.unique(np.round(data/.15),axis=0,return_index=True)[1]]
        print('s',round(s.to_sec()-start,1),*[stats(data,*interval) for interval in [(0,20),(20,30),(30,60),(60,150)]],flush=True)
