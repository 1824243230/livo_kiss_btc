from pathlib import Path
import sys
import yaml
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R

def load(pcd):
    with open(pcd,'rb') as f:
        while True:
            s=f.readline().decode()
            if s.startswith('FIELDS'): size=len(s.split())-1
            if s.startswith('DATA binary'):break
            if len(s)==0:raise ValueError()
        return np.fromfile(f,'f4').reshape(-1,size)[:,:3].astype(float)

def cloud(pcd):
    d=yaml.safe_load((pcd.parent/(pcd.name+'.yaml') if pcd.name.startswith('optimized') else pcd.with_suffix('.yaml')).read_text())
    g=np.asarray(d['gravity'])
    if np.linalg.norm(g)<.1:g=np.asarray(d['specific_force_axis'])
    g/=np.linalg.norm(g)
    v=np.cross(g,[0,0,-1.]);r=R.from_quat([*v,1-g[-1]])
    return r.apply(load(pcd)),r

def plane(a):
    tree=cKDTree(a)
    idx=tree.query(a,12)[1]
    diff=a[idx]
    diff-=diff.mean(axis=1)[:,None,:]
    val,vec=np.linalg.eigh(diff.transpose(0,2,1)@diff/12.)
    good=(val[:,1]>.01)&(val[:,0]<.25*val[:,1])
    return vec[:,:,0],good
def props(a):
    e,v=np.linalg.eigh(np.cov(a.T))
    print('N',len(a),'PCA',np.round(e,3),np.round(v,3),'center',np.round(a.mean(axis=0),3))
    print('percentiles',np.round(np.percentile(a,[0,5,50,95,100],axis=0),2))
    n,g=plane(a)
    W=g&(np.abs(n[:,2])<.45)
    H=g&(np.abs(n[:,2])>.93)
    print('W H',W.sum(),H.sum())
    for vec in [n[W],n[H]]:
        q=vec@(np.linalg.eigh(vec.T@vec)[1][:,-1])
        vec=vec[q>.95].tolist()+(-vec[q<-.95]).tolist()
        print(len(vec),np.round(np.mean(vec,axis=0),4))
    if W.any():
        bins=np.histogram(np.rad2deg(np.arctan2(n[W,1],n[W,0]))%180,bins=np.arange(181))[0];print('yaw',[(v,bins[v]) for v in np.argsort(bins)[-8:]])
if __name__=='__main__':
    for name in sys.argv[1:]:
        print(name); a,r=cloud(Path(name));props(a)
