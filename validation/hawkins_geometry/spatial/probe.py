"""Vote by dominant normal yaw and crossed occupancy. Rank 3-D near-field distances."""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R

from clouds import cloud, plane
from scipy.ndimage import maximum_filter
import cv2
np.set_printoptions(precision=3,suppress=True)
cv2.setNumThreads(1)
def hist(X):
    n,g=plane(X)
    W=g&(np.abs(n[:,2])<.45)
    h=np.histogram(np.rad2deg(np.arctan2(n[W,1],n[W,0]))%180,bins=np.arange(181))[0]
    return h, X[W],X[(np.abs(n[:,2])>.93)&g]
step=.35
def raster(X,lo,hi):
    shape=np.ceil((hi-lo)/step).astype(int)+1
    P=np.round((X[:,:2]-lo)/step).astype(int)
    out=np.zeros(shape,np.float32)
    out[tuple(P.T)]=1
    return out
def row(X):
    return np.round(np.asarray(X),3)
def run(Q,M):
    h,w,H=hist(Q)
    votes=np.real(np.fft.ifft(np.conj(np.fft.fft(h))*np.fft.fft(mh)))
    yaws=np.nonzero(maximum_filter(votes,size=9,mode='wrap')==votes)[0]
    yaws=sorted(yaws,key=lambda i:-votes[i])[:6]
    print('yaw',[(i,round(votes[i]/votes.max(),3))for i in yaws],flush=True)
    size=np.ceil(np.max(np.linalg.norm(Q[:,:2],axis=1))/step)*step
    lo=mw[:,:2].min(axis=0)-size
    hi=mw[:,:2].max(axis=0)+size
    map_grid=cv2.GaussianBlur(raster(mw,lo,hi),(5,5),.85)
    all_matches=[]
    for deg in list(yaws)+list(np.array(yaws)-180):
        rotation=R.from_euler('z',deg,degrees=True)
        q=rotation.apply(w)
        query=raster(q,np.array([-size,-size]),size)
        score=cv2.matchTemplate(map_grid,query,cv2.TM_CCORR)/query.sum()
        for j in range(16):
            _,val,_,(y,x)=cv2.minMaxLoc(score)
            xy=lo+size+step*np.array([x,y])
            cv2.circle(score,(y,x),int(2/step),0.,-1)
            all_matches.append((val,deg,xy))
    all_matches=sorted(all_matches,key=lambda p:-p[0])[:80]
    results=[]
    for j,(v,deg,xy) in enumerate(all_matches):
        rotation=R.from_euler('z',deg,degrees=True)
        q=rotation.apply(H)
        dist,idx=Htree.query(q[:,:2]+xy)
        dz=(mH[idx,2]-q[:,2])[dist<2*step]
        if not len(dz):continue
        dz=np.sort(dz)
        best=np.argmax(np.searchsorted(dz,dz+2*step,side='right')-np.arange(len(dz)))
        z=np.median(dz[best:np.searchsorted(dz,dz[best]+2*step,side='right')])
        pos=np.r_[xy,z]
        aligned=rotation.apply(Q)+pos
        d,k=Mtree.query(aligned)
        normal_score=np.mean(np.exp(-.5*(d/.3)**2))
        results.append((normal_score,j,round(v,3),deg,row(pos),np.round(np.percentile(d,[50,75,90,95,99]),2)))
    for r in sorted(results,reverse=True)[:12]:
        print(*r,flush=True)
if __name__=='__main__':
    M,_=cloud(Path(sys.argv[1]))
    mh,mw,mH=hist(M);Mtree=cKDTree(M);Htree=cKDTree(mH[:,:2])
    for query in sys.argv[2:]:
        Q,_=cloud(Path(query))
        print(query,flush=True)
        run(Q,M)
