from eval import *
import csv
base=H.parent/'hawkins_corridor/outbound/mapping'
est=c.read_tum(base/'raw_trajectory.tum')
times=(est.times/1e9-t0)
def walls(id,T,R):
 cloud=c.read_cloud(base/'submaps'/f'{id}.pcd')
 pts=cloud@R.T
 angle=np.deg2rad(19 if T<70 else -31)
 x=pts[:,0]*np.cos(angle)+pts[:,1]*np.sin(angle)
 y=pts[:,1]*np.cos(angle)-pts[:,0]*np.sin(angle)
 m=(np.abs(x)<18)&(np.abs(y)<8)
 x,y=x[m],y[m]
 if len(x)<100:return np.nan,np.nan
 scores=[]
 for a in np.arange(-7,7,.1):
  yy=y-np.tan(np.deg2rad(a))*x
  counts,bins=np.histogram(yy,bins=np.arange(-10,10,.04))
  scores.append([np.sum(counts**2),a,np.max(counts)])
 votes,a,peak=max(scores)
 return np.rad2deg(angle)+a,int(peak)
if __name__=='__main__':
 for r in list(csv.DictReader((base/'submaps.csv').open()))[::4]:
  T=int(r['stamp_ns'])/1e9-t0
  i=np.argmin(abs(times-T))
  if T<10 or 65<T<94 or T>123: continue
  print(round(T,1),'GT world wall',walls(int(r['id']),T,sg(T).as_matrix()),'est world wall',walls(int(r['id']),T,est.poses[i,:3,:3]))
