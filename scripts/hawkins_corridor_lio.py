#!/usr/bin/python3
"""Hawkins LiDAR ablations. ROS acquisition and ground truth scoring run separately."""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import numpy as np
import yaml

import hawkins_recovery as h
from hawkins_recovery import (ROOT, PKG, DATA, ODOM, TOPICS, sha, dump, require, freeze, check,
                              log_guard, cloud_end, change_suffix)

MODES = {'P0':None, 'B':None, 'S':'shadow', 'C':'control', 'H':'project', 'K':'structure',
         'I':'intensity', 'F':'combined', 'Z0':'baseline', 'Z':'combined'}
SCRIPT = Path(__file__).resolve()
ISOLATE = SCRIPT.with_name('corridor_isolate.py')
BAG_SHA = '4e395458a6802a9a94c645b6e88115006a5b6d1cd97648afb023139470e45e99'
MASK_SHA = '2887ea42649b015576f467cc25b34507be4450fc6ef39421e254c745a6fe5723'


def parameters(group):
    require(group in MODES, 'unknown trial')
    return dict(mode=MODES[group],zero_visual=group.startswith('Z')) if MODES[group] else {}


def groups(group):
    if group=='all':
        return list(MODES)
    require(group in MODES,'unknown group')
    return [group]


def passed(rows):
    return len(rows)==2 and all(0<=r['ate_rmse_m']<=.1 and 0<=r['p95_ms']<100
                                and not r['backlog'] for r in rows)


def inputs():
    files = dict(h.inputs(),capture=SCRIPT,isolator=ISOLATE,rectify=ROOT/'validation/hawkins_corridor/rectify.yaml')
    for lib in ('libceres.so.2.1.0','libpmc.so','libsmall_gicp.so'):
        files[lib] = ROOT/'.deps/install/lib'/lib
    return files


def registered(root,group):
    base = root/('P0' if group=='P0' else 'new')
    info = check(base,inputs())
    require(info['inputs']['bag']==BAG_SHA and info['inputs']['mask']==MASK_SHA,'wrong input')
    if group!='P0':
        prev = json.loads((root/'P0/manifest.json').read_text())
        for key in ('raw','mask','config','bag','rectify','capture','isolator','runner','ros_wrapper'):
            require(info['inputs'][key]==prev['inputs'][key], 'trial mismatch '+key)
    return info


def perturb(topic,msg,variant,elapsed):
    if variant=='future' and elapsed>12e9:
        change_suffix(topic,msg)
    if topic==TOPICS[0]:
        if variant=='pixels':
            change_suffix(topic,msg)
        if variant=='dark' and 5e9<=elapsed<10e9:
            data = np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step).copy()
            data[:,:msg.step//2 if elapsed<7e9 else msg.step] = 0
            msg.data=data.tobytes()
        if variant=='gap' and 5e9<=elapsed<8e9:
            return False
    return True

def capture(out, group, info, suffix=None):
    import rospy
    import rosbag
    import rosnode
    import rosgraph
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    from sensor_msgs.msg import Image, Imu, PointCloud2
    session = 'rc2_'+uuid.uuid4().hex
    out.mkdir(parents=True)
    config = yaml.safe_load(inputs()['config'].read_text())
    config['evaluation'].update(enabled=True, record_observations=True,
        pose_validity_session=session, pose_validity_wait_for_observer=True)
    if parameters(group):
        config['saif']['corridor_lio'] = parameters(group)
    (out/'config.yaml').write_text(yaml.safe_dump(config))
    args = ['yh_livo','mapping_long_corridor.launch','params_file:='+str(out/'config.yaml'),
            'image_valid_mask:='+str(DATA/'valid_mask.png'),'seq_name:='+session,
            'output_dir:='+str(out),'use_rviz:=false','save_pcd:=false']
    (out/'params.yaml').write_bytes(subprocess.check_output(['roslaunch','--dump-params']+args))
    dump(out/'manifest.json',dict(info,group=group,session=session,launch=args))
    rospy.init_node('rc2_delivery', disable_signals=True)
    publishers = {k:rospy.Publisher(k,t,queue_size=512) for k,t in zip(TOPICS,(Image,Imu,PointCloud2))}
    count = {ODOM:0, '/tf':0}

    def record(topic,msg,at):
        if msg.header.frame_id != 'camera_init' or msg.child_frame_id != 'aft_mapped':
            return
        if topic==ODOM:
            p,q,c = msg.pose.pose.position,msg.pose.pose.orientation,msg.pose.covariance
        else:
            p,q,c = msg.transform.translation,msg.transform.rotation,[]
        msg.header.seq = 0
        b = io.BytesIO()
        msg.serialize(b)
        count[topic] += 1
        obs.write(json.dumps(dict(topic=topic,stream_seq=count[topic],received=at,
            source_ns=msg.header.stamp.to_nsec(),digest=hashlib.sha256(b.getvalue()).hexdigest(),
            pose=[p.x,p.y,p.z,q.x,q.y,q.z,q.w],cov=c))+'\n')

    def transforms(msg):
        at = time.monotonic_ns()
        for transform in msg.transforms:
            record('/tf',transform,at)

    with log_guard(out,session), rosbag.Bag(str(DATA/'livo.bag')) as bag, \
            (out/'observer.jsonl').open('x',buffering=1) as obs, \
            (out/'delivery.csv').open('x',buffering=1) as delivery, (out/'launch.log').open('x') as log:
        if suffix is not None:
            proof = (out/'input_digest.csv').open('x')
            proof.write('topic,ns,digest\n')
        subs = [rospy.Subscriber(ODOM, Odometry,lambda m:record(ODOM,m,time.monotonic_ns()),queue_size=512),
                rospy.Subscriber('/tf',TFMessage,transforms,queue_size=512)]
        proc = subprocess.Popen(['/usr/bin/python3','-B',str(ISOLATE),str(out),str(DATA/'valid_mask.png'),
                                 'roslaunch','--skip-log-check']+args,stdout=log,stderr=subprocess.STDOUT)
        prefix = '/laserMapping/evaluation/pose_validity_observer_'
        try:
            deadline = time.monotonic()+9
            while not all(p.get_num_connections() for p in subs+list(publishers.values())):
                require(proc.poll() is None and time.monotonic()<deadline, 'ROS connection timeout')
                time.sleep(.02)
            # Bind the actual process, including all dynamically loaded workspace libraries.
            import xmlrpc.client
            uri = rosnode.get_api_uri(rosgraph.Master('/rc2_delivery'),'/laserMapping')
            pid = xmlrpc.client.ServerProxy(uri).getPid('/rc2_delivery')[2]
            process = Path('/proc')/str(pid)
            libs = (process/'maps').read_text()
            require((process/'exe').resolve()==inputs()['node'], 'incorrect mapping executable')
            loaded = {Path(line.split()[-1]).resolve() for line in libs.splitlines()
                      if str(ROOT)+'/' in line and '.so' in line.split()[-1]}
            expected_libs = {path.resolve() for path in inputs().values() if '.so' in path.name}
            require(loaded==expected_libs, 'incorrect local libraries: '+str(loaded^expected_libs))
            dump(out/'libraries.json', {str(p):sha(p) for p in loaded})
            links = xmlrpc.client.ServerProxy(uri).getSubscriptions('/rc2_delivery')[2]
            image_topics = [k for k,t in links if t.startswith('sensor_msgs/Image') or t.endswith('CompressedImage')]
            require(image_topics==[TOPICS[0]],'unexpected camera subscription')
            dump(out/'subscriptions.json',links)
            dump(out/'runtime.json',dict(pid=pid,arch=os.uname().machine,hostname=os.uname().nodename,
                cpu=os.cpu_count(),omp=os.environ['OMP_NUM_THREADS'],blas=os.environ['OPENBLAS_NUM_THREADS']))
            expected = yaml.safe_load((out/'params.yaml').read_text())
            actual = rospy.get_param('/laserMapping')
            for name,value in expected.items():
                param = actual
                for field in name.split('/')[2:]:
                    param = param[field]
                require(param==value,'runtime parameter changed: '+name)
            require(yaml.safe_load((out/'config.yaml').read_text())==config, 'run config changed')
            rospy.set_param(prefix+'ready',session)
            time.sleep(.2)
            require(rospy.get_param(prefix+'ready')==session,'start handshake failed')
            delivery.write('topic,header_ns,coverage_ns,plan_ns,sent_ns\n')
            offset = None
            last = 0
            for k,m,stamp in bag.read_messages():
                ns = m.header.stamp.to_nsec()
                require(ns==stamp.to_nsec() and ns>=last and k in publishers, 'sensor time changed')
                if offset is None:
                    first_ns = ns
                if suffix is not None:
                    if ns-first_ns>15000000000:
                        break
                    if not perturb(k,m,suffix,ns-first_ns):
                        continue
                    payload = io.BytesIO()
                    m.serialize(payload)
                    proof.write(f'{k},{ns},{hashlib.sha256(payload.getvalue()).hexdigest()}\n')
                last = ns
                coverage = cloud_end(m) if k==TOPICS[2] else ns
                if offset is None:
                    offset = time.monotonic_ns()+100000000-ns
                plan = offset+ns
                wait = plan-time.monotonic_ns()
                if wait>0:
                    time.sleep(wait/1e9)
                require(proc.poll() is None,'mapper stopped early')
                sent = time.monotonic_ns()
                publishers[k].publish(m)
                delivery.write(f'{k},{ns},{coverage},{plan},{sent}\n')
            time.sleep(2.)
            rospy.set_param(prefix+'drained',session)
            require(rospy.get_param(prefix+'drained')==session, 'end handshake failed')
            dump(out/'handshake.json',dict(session=session,counts=count))
        finally:
            if suffix is not None:
                proof.close()
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait(timeout=30)
            for sub in subs:
                sub.unregister()
    require(yaml.safe_load((out/'config.yaml').read_text())==config,'run config changed')
    print(group, count,flush=True)



def worker(root, group, n, variant):
    info = registered(root,group)
    out = root/('prefix' if variant else 'runs')/(group+'-'+(variant or str(n)))
    capture(out, group, info, variant)
    require('Landlock enforced' in (out/'launch.log').read_text(errors='replace'),'missing isolation proof')
    require(info==registered(root,group),'changed capture')
    dump(out/'sealed.json',{p.name:sha(p) for p in out.iterdir() if p.is_file()})


def run_one(root, group, n, variant=None):
    cmd = ['/usr/bin/python3','-B',str(PKG/'tests/run_ros_test.py'),'--timeout','480','--',
           '/usr/bin/python3','-B',str(SCRIPT),'worker','--root',str(root),'--group',group,'--trial',str(n)]
    if variant:
        cmd.extend(['--variant',variant])
    print('Starting', group, variant or n, flush=True)
    subprocess.run(cmd,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4'),check=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('action', choices=('freeze','worker','capture','verify','matrix','prefix','audit-fields'))
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--group',choices=list(MODES)+['all'],default='P0')
    p.add_argument('--trial',type=int,choices=(1,2))
    p.add_argument('--variant',choices=['original','future','pixels','dark','gap'])
    args = p.parse_args()
    root = args.root.resolve()
    if args.action=='freeze':
        require(args.group in ('P0','B'),'bad freeze group')
        if args.group=='P0':
            root.mkdir(parents=True,exist_ok=False)
        else:
            for n in (1,2):
                h.validate_seal(root/f'runs/P0-{n}',{'observer.jsonl','libraries.json'})
        require(sha(DATA/'livo.bag')==BAG_SHA and sha(DATA/'valid_mask.png')==MASK_SHA,'wrong sensor set')
        return freeze(root/('P0' if args.group=='P0' else 'new'),inputs())
    if args.action=='worker':
        return worker(root,args.group,args.trial,args.variant)
    if args.action=='capture':
        require(args.group in MODES,'invalid capture')
        for n in ([args.trial] if args.trial else [1,2]):
            run_one(root,args.group,n,args.variant)
        return
    import corridor_score
    corridor_score.dispatch(root,args.action,args.group)


if __name__=='__main__':
    main()
