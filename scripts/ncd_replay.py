"""External Medium replay, evidence collection and offline trial scoring."""
import argparse
from collections import Counter
from bisect import bisect_right
import contextlib
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import threading
import time

import numpy as np
import ncd_common as c
import ncd_medium as medium


@contextlib.contextmanager
def child(command, log, env):
    with log.open('w') as out:
        p=subprocess.Popen(command,stdout=out,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        try:
            yield p
        finally:
            for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
                if p.poll() is not None: break
                try:
                    os.killpg(p.pid,sig)
                    p.wait(timeout=4)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue


def wait_for(check, seconds, label, process=None):
    until=time.monotonic()+seconds
    while time.monotonic()<until:
        if check(): return
        if process is not None and process.poll() is not None:
            raise RuntimeError(label+': process exited')
        time.sleep(.05)
    raise RuntimeError('timeout: '+label)


def sensor_connections_ready(rows,profile):
    # A master registration alone can precede the subscriber's TCPROS handshake.
    received={row[4] for row in rows if len(row)>=6 and row[2]=='i' and row[5]}
    return all(profile[k] in received for k in ('lidar','imu','image'))


def localize(run,m,selected):
    import evaluate_ncd as cli
    prior,identity=cli.frozen_map(run,m)
    if cli.source_identity()!=m['source_sha256']: raise ValueError('source snapshot changed')
    streams=m['sequences']['medium']
    first_ns=streams['streams']['lidar']['first_header_ns']
    full_alias=next((s['id'] for s in m['starts'] if s['segment_ns'][0]<=first_ns<=s['segment_ns'][1]),'full')
    plans=[dict(id='full',key=full_alias,offset=0.)]
    plans.extend(dict(id=s['id'],key=s['id'],offset=s['offset']) for s in m['starts'])
    if selected!='all':
        plans=[s for s in plans if s['id']==selected]
        if not plans: raise ValueError('unknown start: '+selected)
    failures=[]
    for start in plans:
        parent=run/'medium'/start['id']
        parent.mkdir(parents=True,exist_ok=True)
        path=parent/('attempt-%020d'%time.time_ns())
        c.new_dir(path)
        request=dict(start=start['key'],plan=start['id'],offset=start['offset'],
                     created_ns=time.time_ns(),map=identity,manifest_sha256=c.sha(run/'manifest.json'))
        c.write_json(path/'request.json',request)
        cmd=cli.launch_args(m['profile']['camera'],path,prior=prior,sim=True)
        pp=cli.verified_params(cmd,m['effective']['medium'],{'/laserMapping/evaluation/output_dir'})
        c.write_json(path/'params.json',pp)
        rc=subprocess.call([sys.executable,__file__,'--worker',str(run),str(path)],env=cli.sensor_env())
        if rc: failures.append(path.name)
    return 2 if failures else 0


def capture(run,trial,query='medium',prior=None,launch_command=None,on_ready=None):
    import rosbag
    import rospy
    import rosgraph
    from rosgraph_msgs.msg import Clock
    from sa_livo.msg import LocalizationStatus,LocalizationProgress
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_srvs.srv import SetBool
    import evaluate_ncd as cli
    m=c.read_json(run/'manifest.json')
    request=c.read_json(trial/'request.json')
    sequence=m['sequences'][query]
    profile=m['profile']
    cmd=launch_command or cli.launch_args(profile['camera'],trial,prior=prior or run/'on/optimized_map.pcd',
                                         sim=True,tracking_image_rate_hz=m.get('tracking_image_rate_hz'))
    # Set up the observer before starting the node/player; its watchdog uses monotonic time.
    rospy.init_node('ncd_evidence',anonymous=True,disable_signals=True,disable_rostime=True)
    master=rosgraph.Master(rospy.get_name())
    env=cli.sensor_env()
    since=time.monotonic()
    lock=threading.RLock()
    state={'clock':0.,'progress':0.,'lidar':0.,'status':False}
    handles=[]
    issues=[]
    clock_events=[]
    last_clock=[None,None]
    wait=m['thresholds']['clock_wait_s']
    start,end=sequence['begin']+request['offset'],sequence['end']
    outcome=dict(complete=False,sim_time=False,begin=start,end=end,wait_s=wait)
    running=[False]
    try:
        with (trial/'events.jsonl').open('w',buffering=1) as raw, rosbag.Bag(str(trial/'evidence.bag'),'w') as bag:
            def event(kind,**fields):
                row=dict(wall=time.monotonic()-since,kind=kind,**fields)
                raw.write(json.dumps(row,allow_nan=False)+'\n')
                return row['wall']

            def record(kind,topic):
                def callback(msg):
                    with lock:
                        try:
                            if kind in ('lidar','imu','image'):
                                _,sec,nsec=struct.unpack_from('<III',msg._buff)
                                stamp=sec*c.NS+nsec
                                state[kind]=stamp/c.NS
                                event(kind,ns=stamp,clock=state['clock'])
                                return
                            if kind=='clock':
                                v=msg.clock.to_sec()
                                state['clock']=v
                                w=event(kind,value=v)
                                clock_events.append((w,kind,v))
                                if running[0] and (last_clock[0] is None or last_clock[0]!=v):
                                    last_clock[:]=[v,w]
                            elif kind=='pose':
                                p=msg.pose.pose
                                event(kind,ns=msg.header.stamp.to_nsec(),frame=msg.header.frame_id,
                                      xyz=[p.position.x,p.position.y,p.position.z],
                                      quat=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
                            elif kind=='progress':
                                state['progress']=msg.header.stamp.to_sec()
                                event(kind,ns=msg.header.stamp.to_nsec(),epoch=msg.epoch,valid=msg.valid,
                                      state=msg.state_name,attempt=msg.attempt_id)
                            else:
                                state['status']=True
                                event(kind,ns=msg.source_stamp.to_nsec(),state=msg.state_name,
                                      valid=msg.valid,map_version=msg.map_version,reason=msg.reason,
                                      attempt=msg.attempt_id,match_attempts=msg.attempts)
                            bag.write(topic,msg,t=rospy.Time.from_sec(max(0.,state['clock'])))
                        except Exception as e:
                            if not issues: issues.append(str(e))
                return callback

            topics={'clock':('/clock',Clock),'pose':('/localization/pose',PoseWithCovarianceStamped),
                    'status':('/localization/status',LocalizationStatus),
                    'progress':('/localization/progress',LocalizationProgress),
                    'lidar':(profile['lidar'],rospy.AnyMsg), 'imu':(profile['imu'],rospy.AnyMsg),
                    'image':(profile['image'],rospy.AnyMsg)}
            try:
                for k,(topic,typ) in topics.items():
                    handles.append(rospy.Subscriber(topic,typ,record(k,topic),queue_size=100,buff_size=2**24))
                with child(cmd,trial/'launch.log',env) as mapper:
                    def ready():
                        subs=dict(master.getSystemState()[1])
                        return all('/laserMapping' in subs.get(profile[k],[]) for k in ('lidar','imu','image'))
                    wait_for(ready,180,'map loaded and mapper subscribed',mapper)
                    outcome['sim_time']=rospy.get_param('/use_sim_time',False)
                    if on_ready is not None:
                        on_ready(rospy)
                    if not outcome['sim_time']: raise RuntimeError('use_sim_time is false')
                    player_cmd=['/opt/ros/noetic/lib/rosbag/play','--clock','--pause','--rate','1',
                                '--start',str(request['offset']),'--bags',sequence['bag'],'--topics',
                                profile['lidar'],profile['imu'],profile['image'],'__name:=ncd_player']
                    with child(player_cmd,trial/'player.log',env) as player:
                        event('pause')
                        rospy.wait_for_service('/ncd_player/pause_playback',timeout=30)
                        wait_for(lambda:all(h.get_num_connections()>0 for h in handles),30,'subscriptions',player)
                        if query=='hawkins':
                            from xmlrpc.client import ServerProxy
                            with ServerProxy(master.lookupNode('/laserMapping')) as node:
                                def connected():
                                    code,_,rows=node.getBusInfo(rospy.get_name())
                                    return code==1 and sensor_connections_ready(rows,profile)
                                wait_for(connected,30,'mapper sensor connections',mapper)
                        with lock:
                            wall=event('resume')
                            clock_events.append((wall,'resume',0.))
                            running[0]=True
                            last_clock[1]=wall
                        reply=rospy.ServiceProxy('/ncd_player/pause_playback',SetBool)(False)
                        if not reply.success: raise RuntimeError('could not unpause player: '+reply.message)
                        deadline=time.monotonic()+end-start+60
                        while player.poll() is None:
                            time.sleep(.1)
                            if issues: raise RuntimeError(issues[0])
                            if mapper.poll() is not None: raise RuntimeError('mapper exited before EOF')
                            if time.monotonic()>deadline: raise RuntimeError('external player timed out')
                            if time.monotonic()-since-last_clock[1]>wait:
                                raise RuntimeError('clock stalled during active playback')
                        with lock:
                            running[0]=False
                            w=event('end')
                            clock_events.append((w,'end',0.))
                        problem=medium.clock_issue(outcome['sim_time'],start,end,wait,clock_events,w)
                        if problem: raise RuntimeError(problem)
                        if player.returncode: raise RuntimeError('player exit '+str(player.returncode))
                        wait_for(lambda:state['lidar']>0 and state['progress']>=state['lidar']-.15,
                                 12,'final processed scan',mapper)
                        if issues: raise RuntimeError(issues[0])
                        outcome['complete']=True
            finally:
                for h in handles: h.unregister()
    except Exception as e:
        outcome['error']=str(e)
    outcome.update(last_input_lidar=state['lidar'],last_progress=state['progress'])
    c.write_json(trial/'capture.json',outcome)
    return 0 if outcome['complete'] else 2


def score_attempt(path,m,alignment,truth,identity):
    req=c.read_json(path/'request.json')
    capture=c.read_json(path/'capture.json')
    result=dict(start=req['start'],plan=req['plan'],created_ns=req['created_ns'],verdict='INSUFFICIENT')
    run=path.parents[2]
    if (not identity or req['map']!=identity or req['manifest_sha256']!=c.sha(run/'manifest.json')):
        return dict(result,reason='map or calibration binding mismatch')
    params=c.read_json(path/'params.json')
    clock=[]
    progress=[]
    poses=[]
    statuses=[]
    input_range={}
    damaged=[]
    last_wall=0.
    with (path/'events.jsonl').open() as f:
        for line_no,line in enumerate(f,1):
            try:
                r=json.loads(line)
                if not isinstance(r,dict) or not {'wall','kind'}<=r.keys():
                    raise ValueError('missing event fields')
            except ValueError as e:
                damaged.append('event line %d: %s'%(line_no,e))
                continue
            last_wall=r['wall']
            k=r['kind']
            if k in ('clock','resume','pause','end'):
                clock.append((last_wall,k,r.get('value',0)))
            elif k=='progress': progress.append(r)
            elif k=='pose': poses.append(r)
            elif k=='status': statuses.append(r)
            elif k in ('lidar','imu','image'):
                info=input_range.setdefault(k,dict(count=0,first_ns=r['ns']))
                info.update(count=info['count']+1,last_ns=r['ns'],last_arrival=r['wall'])
    reason=medium.clock_issue(params.get('/use_sim_time') is True and capture['sim_time'],
                              capture['begin'],capture['end'],capture['wait_s'],clock,last_wall)
    match_counts=[s['match_attempts'] for s in statuses if 'match_attempts' in s]
    if not match_counts and (path/'evidence.bag').is_file():
        # Earlier JSONL exports omit the matcher count; the original ROS messages retain it.
        import rosbag
        try:
            with rosbag.Bag(str(path/'evidence.bag')) as bag:
                match_counts=[msg.attempts for _,msg,_ in bag.read_messages(topics=['/localization/status'])]
        except (OSError,rosbag.ROSBagException) as exc:
            damaged.append('status evidence: '+str(exc))
    result.update(sensor_inputs=input_range,last_processed=capture['last_progress'],
                  last_reason=statuses[-1]['reason'] if statuses else None,
                  status_counts=dict(Counter(s['state'] for s in statuses)),
                  status_reasons=dict(Counter(s['reason'] for s in statuses)),
                  epochs=sorted({p['epoch'] for p in progress}),
                  attempt_ids=sorted({p['attempt'] for p in statuses+progress}),
                  match_attempts=max(match_counts,default=None),damaged_events=damaged,
                  pose_messages=len(poses),progress_messages=len(progress),
                  capture_complete=capture['complete'],capture_error=capture.get('error'))
    if reason: return dict(result,verdict='ENV_ERROR',reason=reason)
    if not capture['complete']:
        last_scan=input_range.get('lidar',{}).get('last_ns')
        last_processed=capture.get('last_progress')
        diagnostic=dict(cause='unknown',node_reason=result['last_reason'],lidar_ahead_s=None)
        if last_scan is not None and last_processed:
            diagnostic['lidar_ahead_s']=last_scan/c.NS-last_processed
        if result['last_reason']=='LiDAR or IMU stream is stale':
            diagnostic['cause']='node reported stale sensor input'
        launch_log=path/'launch.log'
        if launch_log.is_file():
            with launch_log.open(errors='replace') as stream:
                for line in stream:
                    if 'input backlog exceeded common/' in line:
                        diagnostic.update(cause='node reported input backlog',node_reason=line.strip())
                        break
        result['progress_diagnostic']=diagnostic
    if not statuses or any(s['map_version']!=identity['version'] for s in statuses):
        return dict(result,reason='missing or mismatched localization status')
    if (not alignment.get('usable') or truth is None) and poses:
        return dict(result,reason='no usable independent alignment')
    windows={}
    for p in progress:
        s=windows.setdefault(p['epoch'],[p['ns'],p['ns'],p['wall'],p['wall']])
        s[1],s[3]=p['ns'],p['wall']
    # Status publication is throttled. Associate by the reported measurement time
    # and attempt in the same epoch, never by the ROS report/publication time.
    status_index={}
    progress_index={}
    for ep,(lo,hi,wall_lo,wall_hi) in windows.items():
        pg=[p for p in progress if p['epoch']==ep]
        progress_index[ep]=([p['ns'] for p in pg],pg)
        matching=sorted((s for s in statuses if lo<=s['ns']<=hi and
                         (len(windows)==1 or wall_lo<=s['wall']<=wall_hi)),
                        key=lambda s:s['ns'])
        status_index[ep]=([s['ns'] for s in matching],matching)
    samples=[]
    for r in poses:
        matches=[ep for ep,(lo,hi,_,_) in windows.items() if lo<=r['ns']<=hi]
        ep=matches[0] if len(matches)==1 and r['frame']=='map' else -1
        if ep in status_index:
            stamps,series=status_index[ep]
            i=bisect_right(stamps,r['ns'])-1
            pg_stamps,pg=progress_index[ep]
            j=bisect_right(pg_stamps,r['ns'])-1
            if (i<0 or j<0 or not series[i]['valid'] or series[i]['state']!='TRACKING'
                    or series[i]['attempt']!=pg[j]['attempt']):
                ep=-1
        samples.append((r['ns'],ep,c.pose(r['xyz'],r['quat'])))
    result.update(medium.score_tracking(progress,samples,lambda t,p:c.world_error(alignment,truth,t,p)))
    if (not capture['complete'] or damaged) and not result.get('false_fixes'):
        result.update(verdict='INSUFFICIENT',reason=capture.get('error','damaged or incomplete capture'))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--worker',action='store_true',required=True)
    parser.add_argument('run',type=Path)
    parser.add_argument('trial',type=Path)
    parser.add_argument('--query',choices=['easy','medium'],default='medium',
                        help='manifest sequence to replay against the prior')
    parser.add_argument('--prior',type=Path,help='prior map PCD (default: RUN/on/optimized_map.pcd)')
    a=parser.parse_args()
    sys.exit(capture(a.run.resolve(),a.trial.resolve(),a.query,a.prior.resolve() if a.prior else None))
