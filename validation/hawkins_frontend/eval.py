from pathlib import Path
import numpy as np, sys
from scipy.spatial.transform import Rotation as Rot, Slerp
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parents[1]/'scripts'))
import ncd_common as c
g=np.loadtxt(next((H.parents[1]/'bag').glob('*/*.csv')),delimiter=',',skiprows=1)
t0=g[0,0]/1e9
t=g[:,0]/1e9-t0
sg=Slerp(t,Rot.from_quat(g[:,4:]))
def score(f,verbose=False):
 est=np.loadtxt(f)
 est=est[(est[:,0]>=t0)&(est[:,0]<=t0+t[-1])]
 s=est[:,0]-t0
 ref=np.stack([np.interp(s,t,g[:,i+1]) for i in range(3)],axis=1)
 rot=sg(s)
 xyz=est[:,1:4]
 V=c.fit_rigid(xyz,ref)
 pred=xyz@V[:3,:3].T+V[:3,3]
 q=Rot.from_matrix(V[:3,:3])*Rot.from_quat(est[:,4:])
 de=pred-ref
 e=np.linalg.norm(de,axis=1)
 da=(q*rot.inv()).as_rotvec()*180/np.pi
 a=np.linalg.norm(da,axis=1)
 dist=np.linalg.norm(np.diff(xyz,axis=0),axis=1)
 dist2=np.linalg.norm(np.diff(ref,axis=0),axis=1)
 fmt=lambda x:np.round(x,3)
 print(f,len(e),'range',fmt([s[0],s[-1]]),'RMSE,P50,P95,max',fmt([np.mean(e**2)**.5,np.median(e),np.quantile(e,.95),np.max(e)]),'angles',fmt([np.mean(a**2)**.5,np.quantile(a,.95)]),'length m',fmt([sum(dist),sum(dist2)]))
 if verbose: 
  print(V)
  print("t | xyz gt | err | q err | gap to prev | mismatch")
  for i,j in zip(range(0,len(e)-49,50),range(50,len(e),50)):
   delta=np.linalg.norm(ref[j]-ref[i]); delta_p=np.linalg.norm(xyz[j]-xyz[i])
   print(f"{s[j]:5.1f}",ref[j].round(1),de[j].round(2),da[j].round(2), f"{delta:5.1f} {delta_p-delta:+.2f}")
 return dict(time=s,gt=ref,pred=pred,err=de,ang=da,dis=dist)
if __name__=='__main__':
 for name in sys.argv[1:]: score(name,True)
