from pathlib import Path
import cv2,numpy as np,rosbag,rospy
import json
cv2.setNumThreads(1)
root=Path(__file__).resolve().parents[3]/'hawkins_v2/input'
split=json.loads((root/'outbound.json').read_text())
t0,stop=split['t0'],split['turn']
dtype=np.dtype([('xyz','<f4',3),('intensity','<f4'),('ring','<u2'),('time','<f4')])
with rosbag.Bag(str(root/'outbound.bag')) as bag:
 for flag,a,b in [('start',-1.,7.),('end',119.,(stop-t0)/1e9),('middle',70.,90.)]:
  imu=[];camera=[];lidar=[];frames=[];rays=[];indices=[]
  period=lambda x:rospy.Time.from_sec(t0/1e9+x)
  for topic,m,t in bag.read_messages(start_time=period(a),end_time=period(b)):
   n=t.to_nsec();assert n==m.header.stamp.to_nsec() and n<stop
   if topic.endswith('/data'):
    w=m.angular_velocity;g=m.linear_acceleration
    imu.append([n-t0,w.x,w.y,w.z,g.x,g.y,g.z])
   elif topic.endswith('/image_rect'):
    img=cv2.cvtColor(np.frombuffer(m.data,np.uint8).reshape((480,640,3)),cv2.COLOR_BGR2GRAY)
    camera.append(n);frames.append(img)
   elif topic.endswith('_points'):
    arr=np.frombuffer(m.data,dtype=dtype)
    assert len(arr)==m.width
    p=arr['xyz'];d=np.linalg.norm(p,axis=1)
    use=np.where((d>2)&(d<20)&(arr['ring']<16)&np.isfinite(arr['time']))[0]
    lidar.append(n);rays.append(p[use]);indices.append(use)
  print(flag,len(imu),len(lidar),len(camera),flush=True)
  np.savez(flag,imu=imu,camera=camera,frames=frames,lidar=lidar,rays=np.vstack(rays),index=np.concatenate(indices),sizes=[len(x) for x in indices],t0=t0)
samples=[np.load(name+'.npz')['imu'] for name in ('start','middle','end')]
np.savez_compressed('imu-check.npz',t0=t0,imu=np.vstack(samples))
