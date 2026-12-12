"""Materialize a short, sensor-only diagnostic stream. No poses or reference required."""
import rosbag
import struct,sys
import numpy as np
from pathlib import Path
p=Path(__file__).parent
for name in sys.argv[1:]:
    lidar=[];inertial=[]
    with rosbag.Bag(str(p.parents[1]/'hawkins_v2'/'input'/('motion_'+name+'.bag'))) as b:
        for t,m,_ in b.read_messages(topics=['/velodyne_points','/imu/data']):
            if t=='/imu/data':
                v,w=m.linear_acceleration,m.angular_velocity
                inertial.append([m.header.stamp.to_sec(),v.x,v.y,v.z,w.x,w.y,w.z])
            else:
                assert m.point_step==22
                a=np.frombuffer(m.data,dtype=[('xyz','3f'),('i','f'),('r','H'),('t','f')])[::3]
                r2=(a['xyz']**2).sum(1)
                a=a[(r2>4)&(r2<=150**2)&(a['r']<16)&(a['t']>=0)]
                dur=float(np.max(a['t']*1000))/1000
                end=m.header.stamp.to_sec()+dur
                data=np.column_stack([a['xyz'],(a['t']*1000).astype(float)/1000-dur]).astype('f')
                lidar.append((m.header.stamp.to_nsec(),end,data))
    imu=np.array(inertial)
    with open(p/(name+'.bin'),'wb') as f:
        j=0
        for header,t,cloud in lidar:
            k=np.searchsorted(imu[:,0],t,side='right')
            if k>=len(imu):break
            data=imu[j:k+1].copy();j=k-1
            if data[-2,0]<t:
                data[-1]=data[-2]+(t-data[-2,0])/(data[-1,0]-data[-2,0])*(data[-1]-data[-2])
            else:data=data[:-1]
            f.write(struct.pack('<QdII',header,t,len(data),len(cloud)))
            f.write(data.tobytes());f.write(cloud.tobytes())
    print(name,lidar[0][:2],len(lidar),flush=True)
