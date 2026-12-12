from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
import sys,struct
from acceleration import data
for p in map(Path,sys.argv[1:]):
    a=np.loadtxt(p); ts=a[:,1]
    records=list(data(p.with_name(p.stem.split('-')[-1]+'.bin')))
    stamps=np.array([j for j,_ in records])
    start,=[i for i in range(len(stamps)-len(ts)+1) if np.allclose(stamps[i:i+len(ts)]-stamps[i],ts,rtol=0,atol=1.e-5)]
    records=records[start:start+len(a)]
    extrinsic=R.from_matrix([[.999991859723,-.000516138108,.004001760674],[.000519624185,.999999486419,-.000870145088],[-.004001309504,.000872217416,.999991614344]])
    poses=R.from_quat(a[:,8:12])*extrinsic.inv()
    imu=a[-1,12:15]
    p0=a[:,2:5]-poses.apply([.08,.029,.03])
    f=[]
    for i in range(1,len(ts)):
        ss=records[i][1]
        dt=ts[i]-ts[i-1]
        frac=np.clip((ss[:,0]-records[i-1][0])/dt,0,1)
        d=(poses[i-1].inv()*poses[i]).as_rotvec()
        fs=(poses[i-1]*R.from_rotvec(frac[:,None]*d)).apply(ss[:,1:4])+imu
        f.append(np.trapz(fs,frac,axis=0)*dt)
    v=np.r_[[[0.,0.,0.]],np.cumsum(f,axis=0)]
    raw=np.diff(p0,axis=0)/np.diff(ts)[:,None]
    offs=raw-(v[1:]+v[:-1])*.5
    print(p,imu)
    for i in range(0,len(raw)-4,5):
        print('%5.2f imu dv %6.2f speed %6.2f estimated v0 %6.2f v0(y,z) %6.2f %6.2f'%(ts[i],v[i,0],np.mean(raw[i:i+5,0]),*np.mean(offs[i:i+5],axis=0)))
