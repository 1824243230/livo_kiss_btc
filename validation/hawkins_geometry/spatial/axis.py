"""Print vertical normal support across the dominant wall direction."""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

from clouds import cloud, plane
np.set_printoptions(precision=3,suppress=True)

for file in sys.argv[1:]:
    q,_=cloud(Path(file));print(file)
    n,g=plane(q);w=g & (np.abs(n[:,2])<.45)
    histo=np.histogram(np.rad2deg(np.arctan2(n[w,1],n[w,0]))%180,bins=np.arange(181))[0]
    peak=np.argmax(histo)
    U=R.from_euler('z',90.-peak-.5,degrees=True)
    a=U.apply(q);b=U.apply(n)
    print('mean',np.mean(a,axis=0),'norm peak',peak)
    for mask in (w & (np.abs(b[:,0])>.93),w & (np.abs(b[:,1])>.93),g&(np.abs(n[:,2])>.93)):
        if not mask.any():print("mask 0");continue
        print('mask',mask.sum(),np.round(np.percentile(a[mask],[0,25,50,75,100],axis=0),2))
    print('axis, min/max ys, min/max zs, N endpoints perpendicular')
    for col in np.arange(np.floor(a[:,0].min()), np.ceil(a[:,0].max())).astype(int):
        mask=(a[:,0]>col)&(a[:,0]<col+1)
        if mask.sum()<8:continue
        print(col,*np.round(np.percentile(a[mask,1],[1,99]),2),*np.round(np.percentile(a[mask,2],[1,99]),2),np.sum(mask&w&(np.abs(b[:,0])>.93)))
