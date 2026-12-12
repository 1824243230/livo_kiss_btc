from eval import *
import csv
from scipy.spatial import cKDTree
base=H.parent/'hawkins_corridor/outbound/mapping'
est=c.read_tum(base/'raw_trajectory.tum')
times=(est.times/1e9-t0)
def subs():
 clouds=[]
 for r in list(csv.DictReader((base/'submaps.csv').open())):
  T=int(r['stamp_ns'])/1e9-t0
  i=np.argmin(abs(times-T))
  xyz=c.read_cloud(base/'submaps'/(r['id']+'.pcd'))
  valid=np.linalg.norm(xyz,axis=1)<40; xyz=xyz[valid]
  est_pts=xyz@est.poses[i,:3,:3].T+est.poses[i,:3,3]
  gt_xyz=np.array([np.interp(T,t,g[:,k+1]) for k in range(3)])
  gt_pts=xyz@sg(T).as_matrix().T+gt_xyz
  clouds.append((T,est_pts,gt_pts))
 return clouds
if __name__=='__main__':
 clouds=subs()
 for sep in [1,3,6]:
  rows=[]
  for a,b in zip(clouds,clouds[sep:]):
   T=a[0]
   s=[cKDTree(v).query(u,k=1)[0] for u,v in zip(a[1:],b[1:])]
   rows.append([T,*[np.mean(d<.25) for d in s]])
  x=np.array(rows)
  for start,stop in [(10,60),(67,88),(92,117),(118,124)]:
   q=x[(x[:,0]>start)&(x[:,0]<stop)]
   print(f'Separation {sep}, segment {start}-{stop}: est={np.mean(q[:,1]):.3f} GT={np.mean(q[:,2]):.3f}')
