#!/usr/bin/python3
"""Run one mapping/localization pair under the caller's isolated ROS master."""
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid

import ncd_common as common


def process(command, log, timeout):
    # Inherit the outer runner's process group so its cancellation reaches roslaunch.
    with Path(log).open('w') as output:
        subprocess.run(command, stdout=output, stderr=subprocess.STDOUT, check=True, timeout=timeout)


def collect(output, settings, session):
    import rospy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from tf2_msgs.msg import TFMessage
    from yh_livo.msg import LocalizationStatus, LocalizationProgress

    rospy.init_node('validation_observer', anonymous=True, disable_signals=True)
    lock = threading.Lock()
    path = output/'localization_events.jsonl'
    topics = {'/localization/pose':PoseWithCovarianceStamped, '/aft_mapped_to_init':Odometry,
              '/mavros/vision_pose/pose':PoseStamped, '/LIVO2/imu_propagate':Odometry,
              '/path':RosPath, '/tf':TFMessage, '/localization/status':LocalizationStatus,
              '/localization/progress':LocalizationProgress}
    errors = []
    with path.open('w') as log:
        def record(msg, topic):
            try:
                if isinstance(msg, (LocalizationStatus, LocalizationProgress)):
                    progress = isinstance(msg, LocalizationProgress)
                    t = msg.header.stamp if progress else msg.source_stamp
                    row = dict(kind='status', source_stamp=t.to_sec(), valid=msg.valid,
                               state=msg.state_name, attempt_id=msg.attempt_id,
                               time_source='processed_sensor' if progress else 'quality')
                    if progress: row['epoch']=msg.epoch
                else:
                    if isinstance(msg, TFMessage):
                        messages=[t for t in msg.transforms if t.header.frame_id=='map']
                    else: messages=[msg]
                    for native in messages:
                        native.header.seq=0
                        if topic=='/path':
                            if not native.poses: continue
                            for sample in native.poses: sample.header.seq=0
                            p=native.poses[-1].pose
                        elif topic=='/tf': p=native.transform
                        elif isinstance(msg,PoseStamped): p=native.pose
                        else: p=native.pose.pose
                        xyz,q=(p.translation,p.rotation) if topic=='/tf' else (p.position,p.orientation)
                        data=io.BytesIO()
                        native.serialize(data)
                        row=dict(kind='pose',topic=topic,session=session,source_ns=native.header.stamp.to_nsec(),
                                 source_stamp=native.header.stamp.to_sec(),digest=hashlib.sha256(data.getvalue()).hexdigest(),
                                 pose=[xyz.x,xyz.y,xyz.z,q.x,q.y,q.z,q.w])
                        with lock: log.write(json.dumps(dict(row,wall=time.monotonic()))+'\n')
                    return
                with lock: log.write(json.dumps(dict(row,wall=time.monotonic()))+'\n')
            except Exception as exc:
                with lock: errors.append(str(exc))
        handles=[rospy.Subscriber(topic,kind,record,callback_args=topic,queue_size=2000) for topic,kind in topics.items()]
        try:
            node='/laserMapping/evaluation/'
            for key,value in [('enabled',True),('pose_validity_session',session),('pose_validity_wait_for_observer',True),
                              ('pose_validity_observer_ready',session)]:
                rospy.set_param(node+key,value)
            command=['roslaunch','yh_livo','localization.launch','sensor_params_file:='+settings['sensor_params'],
                     'camera_params_file:='+settings['camera_params'], 'direct_bag_path:='+settings['bag'],
                     'map_path:='+str(output/'mapping/optimized_map.pcd'),'calibration_id:='+settings['calibration_id'],
                     'output_dir:='+str(output/'localization')]
            if settings.get('localization_overrides'):
                command.append('localization_overrides_file:='+str(Path(settings['localization_overrides']).resolve()))
            if 'motion_query' in settings:
                command.append('motion_query:='+str(settings['motion_query']).lower())
            process(command,output/'localization.log',settings.get('timeout',900))
        finally:
            for handle in handles: handle.unregister()
        if errors: raise ValueError(errors[0])


def run(request):
    s=request['settings']
    out=Path(request['output'])
    mapping_bag=s.get('mapping_bag',s['bag'])
    command=['roslaunch','yh_livo','mapping_livo_loop.launch','params_file:='+s['sensor_params'],
             'camera_params_file:='+s['camera_params'],'direct_bag_path:='+mapping_bag,
             'output_dir:='+str(out/'mapping'),'calibration_id:='+s['calibration_id'],'loop_enabled:=true']
    if 'mapping_img_rate_hz' in s:
        command.append('img_rate_hz:='+str(s['mapping_img_rate_hz']))
    if 'loop_profile_file' in s:
        command.append('loop_profile_file:='+s['loop_profile_file'])
    result=dict(status='BLOCKED')
    try:
        process(command,out/'mapping.log',s.get('timeout',900))
        summary=common.read_json(out/'mapping/backend_summary.json')
        if not summary['finished']: raise ValueError('mapping did not finish')
        common.map_identity(out/'mapping/optimized_map.pcd',s['calibration_id'])
        (out/'localization').mkdir()
        collect(out,s,uuid.uuid4().hex)
        captures=(out/'localization.log').read_text(errors='replace')
        if '[ DIRECT BAG ] finished:' not in captures: raise ValueError('localization did not finish')
        track=common.read_tum(out/'mapping/raw_trajectory.tum')
        result.update(status='PASS',bag_sha256=common.sha(s['bag']),mapping_bag_sha256=common.sha(mapping_bag),
                      mapping_sensor_intervals=[dict(epoch=0,start=int(track.times[0])/1e9,end=int(track.times[-1])/1e9)])
        for key in ('calibration','sensor_params','camera_params'): result[key+'_sha256']=common.sha(s[key])
        if 'loop_profile_file' in s:
            result['loop_profile_sha256']=common.sha(s['loop_profile_file'])
        if 'mapping_img_rate_hz' in s:
            result['mapping_img_rate_hz']=s['mapping_img_rate_hz']
    except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as exc:
        result['reason']=str(exc)
    common.write_json(out/'worker_result.json',result)
    return 0 if result['status']=='PASS' else 2


if __name__=='__main__':
    sys.exit(run(common.read_json(sys.argv[1])))
