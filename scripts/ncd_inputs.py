"""Inspect the selected ROS bag streams and preselect independent stationary starts."""
from pathlib import Path
import numpy as np
import cv2
import rosbag
import rospy
from scipy.spatial import cKDTree
from sensor_msgs import point_cloud2
import ncd_common as c

SEQUENCES={'easy':'2021-07-01-10-37-38-quad-easy','medium':'2021-07-01-11-31-35_0-quad-medium'}


def sensor_profile(camera):
    ids={'cam0':'ncd2021_c1','cam3':'ncd2021_c1_cam3'}
    return dict(id=ids[camera],camera=camera,image='/alphasense_driver_ros/'+camera+'/compressed',
                lidar='/os_cloud_node/points',imu='/alphasense_driver_ros/imu')


def inspect_bag(path,profile):
    types={'image':'sensor_msgs/CompressedImage','lidar':'sensor_msgs/PointCloud2','imu':'sensor_msgs/Imu'}
    result={}
    with rosbag.Bag(str(path)) as bag:
        info=bag.get_type_and_topic_info().topics
        for key,expected in types.items():
            topic=profile[key]
            if topic not in info or info[topic].msg_type!=expected:
                raise ValueError('missing or incorrect ROS topic '+topic)
            _,msg,record=next(bag.read_messages(topics=[topic]))
            row=dict(topic=topic,type=expected,count=info[topic].message_count,frame=msg.header.frame_id,
                     first_record_ns=record.to_nsec(),first_header_ns=msg.header.stamp.to_nsec())
            if key=='image':
                img=cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_UNCHANGED)
                if img is None or img.shape[:2]!=(540,720) or msg.header.frame_id!=profile['camera']+'_sensor_frame':
                    raise ValueError('camera frame or size differs from calibrated input')
                row['size']=[720,540]
            result[key]=row
        return dict(streams=result,begin=bag.get_start_time(),end=bag.get_end_time())


def sampled_scan(msg):
    # ROS PointCloud2 includes row padding and can be organized. Read a sparse grid.
    stride=max(1,int(np.sqrt(msg.width*msg.height/2500)))
    uv=[(x,y) for y in range(0,msg.height,stride) for x in range(0,msg.width,stride)]
    pts=np.array(list(point_cloud2.read_points(msg,field_names=('x','y','z'),skip_nans=True,uvs=uv)))
    if not len(pts): return np.empty((0,3))
    dist=np.linalg.norm(pts,axis=1)
    return pts[(dist>.8)&(dist<20)]


def scan_stationary(anchor,other,cfg):
    if min(len(anchor),len(other))<30: return False
    tree=cKDTree(anchor)
    current=other
    total=np.eye(4)
    for _ in range(8):
        ds,ids=tree.query(current)
        keep=ds<cfg['correspondence_distance']
        if keep.sum()<30 or keep.mean()<.6: return False
        try:
            step=c.fit_rigid(current[keep],anchor[ids[keep]])
        except ValueError:
            return False
        total=step@total
        current=current@step[:3,:3].T+step[:3,3]
        if np.linalg.norm(step-np.eye(4))<1e-4: break
    d,a=c.errors(np.eye(4),total)
    return d<=cfg['stationary_translation'] and a<=cfg['stationary_rotation_deg']


def select_starts(path,profile,medium,easy,cfg,diagnostics=None):
    stats=dict(with_followup=0,in_easy_coverage=0,stationary_reference=0,
               imu_continuous=0,stationary_imu=0,distinct_segments=0,accepted_segments=0)
    stamps,measures=[],[]
    with rosbag.Bag(str(path)) as bag:
        for _,m,_ in bag.read_messages(topics=[profile['imu']]):
            g,a=m.angular_velocity,m.linear_acceleration
            stamps.append(m.header.stamp.to_nsec())
            measures.append([g.x,g.y,g.z,a.x,a.y,a.z])
        stamps,measures=np.array(stamps),np.array(measures)
        if np.any(np.diff(stamps)<=0): raise ValueError('nonmonotonic IMU in selection')
        xyz=medium.poses[:,:3,3]
        coverage=cKDTree(easy.poses[:,:3,3]).query(xyz)[0]<=8
        good=[]
        duration=c.ns(cfg['stationary_seconds'])
        for i,t in enumerate(medium.times):
            if t+35*c.NS>medium.times[-1]: break
            stats['with_followup']+=1
            end=int(np.searchsorted(medium.times,t+duration))
            if end>=len(xyz) or not coverage[i:end+1].all(): continue
            stats['in_easy_coverage']+=1
            if np.any(np.diff(medium.times[i:end+1])>c.MAX_GAP): continue
            if np.linalg.norm(xyz[i:end+1]-xyz[i],axis=1).max()>cfg['stationary_translation']: continue
            if any(c.errors(medium.poses[i],p)[1]>cfg['stationary_rotation_deg'] for p in medium.poses[i:end+1]): continue
            stats['stationary_reference']+=1
            lo,hi=np.searchsorted(stamps,[t,t+duration],side='left')
            part=measures[lo:hi]
            if len(part)<3 or len(part)<.9*200*duration/c.NS or np.max(np.diff(stamps[lo:hi]))>50_000_000: continue
            stats['imu_continuous']+=1
            g,a=part[:,:3],part[:,3:]
            if (np.linalg.norm(g.mean(0))>cfg['gyro_max'] or np.linalg.norm(g.std(0))>cfg['gyro_std_max']
                    or np.linalg.norm(a.std(0))>cfg['acc_std_max']): continue
            good.append((int(t),int(t+duration)))
        stats['stationary_imu']=len(good)
        starts=[]
        # Merge overlapping windows so a long stop enters the denominator once.
        segments=[]
        for lo,hi in good:
            if segments and lo<=segments[-1][1]: segments[-1][1]=hi
            else: segments.append([lo,hi])
        stats['distinct_segments']=len(segments)
        for lo,hi in segments:
            scans=[]
            for _,m,record in bag.read_messages(topics=[profile['lidar']],
                    start_time=rospy.Time.from_sec(lo/c.NS-.5),end_time=rospy.Time.from_sec(hi/c.NS+.5)):
                t=m.header.stamp.to_nsec()
                if lo<=t<=hi:
                    scans.append((record.to_sec(),t,sampled_scan(m)))
            for i,(record,t,anchor) in enumerate(scans):
                window=[v for v in scans[i:] if v[1]<=t+duration+120_000_000]
                if len(window)<cfg['stationary_frames'] or window[-1][1]-t<duration: continue
                if all(scan_stationary(anchor,v[2],cfg) for v in window[1:]):
                    starts.append(dict(id='static_%d'%len(starts),offset=max(0.,record-bag.get_start_time()-.001),
                                       segment_ns=[lo,hi],scan_count=len(window),static_s=(hi-lo)/c.NS))
                    break
        stats['accepted_segments']=len(starts)
        if diagnostics is not None:
            diagnostics.update(stats)
        return starts
