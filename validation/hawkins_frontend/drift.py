from eval import *
import rosbag
def load():
 b=rosbag.Bag(str(H.parent/'hawkins_v2/input/outbound.bag'))
 rows=[]
 for _,m,stamp in b.read_messages(topics=['/imu/data']):
  w=m.angular_velocity
  a=m.linear_acceleration
  rows.append((stamp.to_sec()-t0,w.x,w.y,w.z,a.x,a.y,a.z))
 return np.array(rows)
if __name__=='__main__':
 data=H/'imu.npz'
 if not data.exists():np.savez(data,X=load())
 x=np.load(data)['X']
 i=x[:,0]; w=x[:,1:4];a=x[:,4:7]
 print('static IMU')
 for section in [(2.518,3.53),(2.4,3.5),(4.5,5.5),(70,71),(73,74),(127,129)]:
  pick=(i>section[0])&(i<section[1]); print(section,pick.sum(),w[pick].mean(0),w[pick].std(0),a[pick].mean(0),a[pick].std(0))
 est=c.read_tum(H.parent/'hawkins_corridor/outbound/mapping/raw_trajectory.tum')
 s=est.times/1e9-t0
 is_time=(i>s[0])&(i<s[-1]); i=i[is_time]; w=w[is_time]
 eq=Slerp(s,Rot.from_matrix(est.poses[:,:3,:3]))(i)
 gq=sg(i)
 dt=np.diff(i)
 def avgs(q):
  d=(q[:-1].inv()*q[1:]).as_rotvec()
  return d/dt[:,None]
 vals=np.stack([w[:-1],avgs(eq),avgs(gq)],axis=1)
 print("imu minus measurement bias")
 for j in range(10,131,10):
  pick=(i[:-1]>j-10)&(i[:-1]<j)
  dif=(vals[pick,0:1,:]-vals[pick,1:,:]).mean(0)
  print(j,'vs_est',dif[0].round(5),'vs_gt',dif[1].round(5),'difference',(dif[1]-dif[0]).round(5))
 dif=(vals[:,0:1,:]-vals[:,1:,:]).mean(0)
 print("All:",dif[0],dif[1])
