#!/usr/bin/python3
"""Read the input streams directly from bag headers, independent of the estimator."""
import sys,struct,hashlib
from pathlib import Path
from collections import deque
import rosbag
HERE=Path(__file__).resolve().parents[1]
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
import audit_sensor_input as audit
import ncd_common as c

def main():
    dest=HERE/'provenance'
    files=sorted((ROOT/'dataset').glob('*/*.bag'))
    for bagfile in files:
        hilti=bagfile.name.startswith('exp18')
        name='hilti' if hilti else bagfile.stem.split('-')[-1]
        print('Reading',bagfile,flush=True)
        common={'lidar':'/hesai/pandar','imu':'/alphasense/imu'} if hilti else {'lidar':'/os_cloud_node/points','imu':'/alphasense_driver_ros/imu'}
        cameras={'cam0':'/alphasense/cam0/image_raw'} if hilti else {cam:'/alphasense_driver_ros/'+cam+'/compressed' for cam in ('cam0','cam3')}
        topics={**common,**cameras}
        by_topic={v:k for k,v in topics.items()}
        streams={key:audit.empty_sequence() for key in topics}
        tail={k:deque(maxlen=16) for k in cameras}
        with rosbag.Bag(str(bagfile)) as bag:
            info=bag.get_type_and_topic_info().topics
            record=dict(path=str(bagfile.relative_to(ROOT)),bytes=bagfile.stat().st_size,
                        duration_s=bag.get_end_time()-bag.get_start_time(),
                        all_topics={k:dict(type=x.msg_type,count=x.message_count) for k,x in info.items()})
            for topic,msg,_ in bag.read_messages(list(by_topic),raw=True):
                sec,nsec=struct.unpack_from('<II',msg[1],4)
                key=by_topic[topic]
                audit.observe(streams[key],sec*c.NS+nsec)
                if key in tail:
                    tail[key].append(sec*c.NS+nsec)
        for key,stream in streams.items():
            assert stream['count']==info[topics[key]].message_count
            stream['mean_hz']=(stream['count']-1)*c.NS/(stream['last_ns']-stream['first_ns'])
        for cam,topic in cameras.items():
            group=name if hilti else name+'_'+cam
            actual={key:streams[key] for key in common}
            actual['camera']=streams[cam]
            c.write_json(dest/(group+'_input.json'),dict(**record,topics=dict(common,camera=topic),streams=actual,camera_tail_ns=list(tail[cam])))
            print(group,{k:s['count'] for k,s in actual.items()},flush=True)
if __name__=='__main__':
    main()
