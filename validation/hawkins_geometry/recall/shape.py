from pathlib import Path
import numpy as np
import yaml,sys
from scipy.spatial.transform import Rotation as R
def pcd(f,k=3):
 return np.frombuffer(f.read_bytes().split(b'DATA binary\n')[1],dtype=np.float32).reshape(-1,k)[:,:3]
def query(f):
 q=pcd(f)
 m=yaml.safe_load(f.with_suffix('.yaml').read_text())
 a=-np.array(m.get("specific_force_axis",m['gravity']))
 z=np.array([0,0,1])
 rot=R.from_rotvec(np.cross(a,z)*np.arccos(a[-1])/np.linalg.norm(a[:2]))
 q=rot.apply(q)
 e,V=np.linalg.eigh(np.cov(q[:,:2].T))
 v=V[:,-1]*np.sign(V[0,-1])
 Rq=R.from_rotvec([0,0,-np.arctan2(v[1],v[0])])
 return Rq.apply(q),Rq*rot
if __name__=='__main__':
 for path in sys.argv[1:]:
  f=Path(path)
  q,r=query(f)
  print(f,r.as_euler("xyz",degrees=True))
  for i in range(-18,21,1):
   s=q[(q[:,0]>=i)&(q[:,0]<i+1)]
   if len(s)<10:continue
   print(i,len(s),'Y',np.percentile(s[:,1],[1,10,50,90,99]).round(2),'Z',np.percentile(s[:,2],[1,10,50,90,99]).round(2))
