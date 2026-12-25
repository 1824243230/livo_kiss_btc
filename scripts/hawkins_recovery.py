#!/usr/bin/python3
"""RC2 online experiment. Only the separate verify phase can load reference poses."""
import argparse
import contextlib
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import uuid

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT/'src/yh_livo'
BASE = ROOT/'outputs/corridor_recovery'
DATA = ROOT/'outputs/hawkins_team/input'
ODOM = '/aft_mapped_to_init'
TOPICS = ('/camera_1/image_rect', '/imu/data', '/velodyne_points')
STAGES = {'B0': None, 'B': None, 'S': 'joint', 'G': 'selection', 'V': 'plane',
          'I': 'increment', 'J': 'joint'}
CLOCK = dict(rate=1, clock='monotonic_ns', scheduling='sensor_header', omp=4, blas=1)


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(2**20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def dump(path, obj):
    with path.open('x') as f:
        json.dump(obj, f, sort_keys=True, indent=2, allow_nan=False)


def inputs():
    files = dict(bag=DATA/'livo.bag', mask=DATA/'valid_mask.png',
                 config=PKG/'config/long_corridor.yaml',
                 raw=ROOT/'dataset/Long_Corridor_Rosbag/raw_data_core_2023-07-25-03-01-44.bag',
                 node=ROOT/'devel/lib/yh_livo/fastlivo_mapping')
    files['runner'] = Path(__file__).resolve()
    files['ros_wrapper'] = PKG/'tests/run_ros_test.py'
    for name in ('lio', 'sa_vio', 'laser_mapping', 'imu_proc', 'saif', 'pre',
                 'vio', 'loop_closure', 'vikit_common', 'localization', 'loop_geometry', 'btc_core'):
        files[name] = ROOT/('devel/lib/lib'+name+'.so')
    for sub in ('src', 'include', 'cmake', 'launch'):
        for path in (PKG/sub).rglob('*'):
            if path.is_file():
                files[str(path.relative_to(ROOT))] = path
    for filename in ('CMakeLists.txt', 'package.xml'):
        files[filename] = PKG/filename
    return files


def manifest(files):
    return dict(inputs={k: sha(v) for k,v in files.items()}, clock=CLOCK,
                paths={k: str(p.absolute()) for k,p in files.items()})


def freeze(out, files):
    out.mkdir(parents=True)
    info = manifest(files)
    for k, path in files.items():
        if k not in ('raw','bag'):
            copy = out/'snapshot'/path.relative_to(ROOT if ROOT in path.parents else path.parent)
            copy.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, copy)
            require(sha(copy)==info['inputs'][k], 'file changed during freeze')
    for name, args in [('head',['rev-parse','HEAD']),('changes.patch',['diff','HEAD','--binary']),
                       ('status',['status','--short'])]:
        (out/name).write_bytes(subprocess.check_output(['git']+args, cwd=ROOT))
    dump(out/'manifest.json', info)
    (out/'manifest.sha256').write_text(sha(out/'manifest.json'))


def check(out, files):
    path = out/'manifest.json'
    require(sha(path)==(out/'manifest.sha256').read_text(), 'modified manifest')
    info = json.loads(path.read_text())
    current = manifest(files)
    require(info==current, 'unregistered file, parameter, schedule or binary change')
    return info


def check_stream(pub, obs, n=2756):
    require(len(pub)==len(obs)==n, f'count mismatch: {len(pub)}/{len(obs)}/{n}')
    prev = 0
    for seq,(p,q) in enumerate(zip(pub,obs),1):
        require(p['stream_seq']==q['stream_seq']==seq and p['source_ns']==q['source_ns']>prev
                and p['digest']==q['digest'] and len(q['pose'])==7 and np.isfinite(q['pose']).all()
                and abs(np.linalg.norm(q['pose'][3:])-1)<1e-6 and np.isfinite(q['cov']).all(),
                f'invalid publication at {seq}')
        prev = p['source_ns']


def target(rmse):
    return bool(0 <= rmse <= .1)


def latency(ready, received):
    t, r = map(np.asarray,(ready,received))
    require(len(t)>0 and t.shape==r.shape and np.isfinite([t,r]).all() and
            np.all(t>0) and np.all(r>=t) and np.all(np.diff(t)>0) and np.all(np.diff(r)>=0),
            'invalid timing evidence')
    lag = r-t
    backlog = bool(np.median(lag[t>=t[-1]-30e9])-np.median(lag[t<=t[0]+30e9])>1e8
                   or lag[-1]>1e9)
    sorted_ns = np.sort(lag)
    values = {f'p{p}_ms':float(sorted_ns[(p*len(t)-1)//100])*1e-6 for p in (50,95,99,100)}
    return dict(values, backlog=backlog, passed=not backlog and values['p95_ms']<100,
                max_pending=int(np.max(np.arange(1,len(t)+1)-np.searchsorted(r,t))))


@contextlib.contextmanager
def log_guard(out, session):
    log = PKG/'Log'
    with os_fd(ROOT/'outputs/hawkins_team/backups') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        paths = [log/k for k in ('imu.txt','mat_pre.txt','mat_out.txt')]
        require(not any(p.is_symlink() for p in paths) and not list((log/'result').glob(session+'*')),
                'shared output collision')
        saved = out/'backup'
        current = out/'shared'
        saved.mkdir()
        current.mkdir()
        for path in paths:
            if path.exists():
                shutil.copy2(path,saved/path.name)
        try:
            yield
        finally:
            for path in paths+list((log/'result').glob(session+'*')):
                if path.is_file():
                    path.rename(current/path.name)
                if (saved/path.name).exists():
                    shutil.copy2(saved/path.name,path)


@contextlib.contextmanager
def os_fd(path):
    fd = os.open(path,os.O_RDONLY)
    try:
        yield fd
    finally:
        os.close(fd)


def cloud_end(msg):
    require(msg.point_step==22, 'unregistered cloud layout')
    a = np.frombuffer(msg.data, dtype='3f4,f4,u2,f4')[::3]
    xyz = a['f0']
    d2 = (xyz*xyz).sum(axis=1)
    valid = (d2>.36)&(d2<22500)&(a['f2']<16)&np.isfinite(a['f3'])
    return msg.header.stamp.to_nsec()+int(round(float((a['f3'][valid]*1000).max())*1e6))


def change_suffix(topic,msg):
    if topic==TOPICS[0]:
        msg.data = (255-np.frombuffer(msg.data,dtype=np.uint8)).tobytes()
    elif topic==TOPICS[1]:
        msg.angular_velocity.z += .05
    elif topic==TOPICS[2]:
        points = np.frombuffer(msg.data,dtype='3f4,f4,u2,f4').copy()
        points['f0'][:,0] += np.float32(.12)
        msg.data = points.tobytes()


def prefix_test(root):
    # Both runs use a registered executable but stay outside trajectory scoring.
    for variant in (0,1):
        cmd = ['/usr/bin/python3','-B',str(PKG/'tests/run_ros_test.py'),'--timeout','150','--',
               '/usr/bin/python3','-B',str(Path(__file__).resolve()),'prefix-worker',
               '--trial',str(variant+1),'--root',str(root)]
        subprocess.run(cmd,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4'),check=True)
    result = prefix_evidence(root)
    dump(root/'causality'/'check.json',result)
    print('Equal complete prefix',result['prefix'])


def prefix_evidence(root):
    evidence = []
    frozen = json.loads((root/'new/manifest.json').read_text())
    for variant in (0,1):
        out = root/'causality'/str(variant)
        validate_seal(out,{'observer.jsonl','pose_validity.jsonl','manifest.json','delivery.csv',
                           'recovery_events.csv','observations.csv','runtime.json','input_digest.csv'})
        meta = json.loads((out/'manifest.json').read_text())
        require(meta['suffix']==variant and meta['group']=='J' and
                all(meta[k]==frozen[k] for k in ('inputs','clock','paths')), 'prefix registration')
        sent = read_table(out/'delivery.csv')
        first = int(sent[0]['header_ns'])
        cutoff = first+12000000000
        events = read_table(out/'recovery_events.csv')
        keys = [int(x['event']) for x in events if
                max(int(x[k]) for k in ('image_ns','imu_ns','point_ns'))<=cutoff]
        require(keys==[int(x['header_ns']) for x in read_table(out/'observations.csv')[:len(keys)]]
                and len(keys)>=50, 'incomplete prefix')
        publications = [json.loads(line) for line in (out/'observer.jsonl').read_text().splitlines()]
        trace = [json.loads(line) for line in (out/'pose_validity.jsonl').read_text().splitlines()]
        bind_states(trace,len(events))
        require(trace[-1]['kind']=='end' and trace[-1]['dropped']==0,'prefix publisher incomplete')
        for row in publications:
            verify_payload(row)
        for topic in (ODOM,'/tf'):
            check_stream([x for x in trace if x.get('topic')==topic],
                         [x for x in publications if x['topic']==topic],len(events))
        streams = [[(x['source_ns'],x['digest']) for x in publications if x['topic']==t][:len(keys)]
                   for t in (ODOM,'/tf')]
        digests = read_table(out/'input_digest.csv')
        require(len(digests)==len(sent),'incomplete input sequence')
        if not variant:
            original = digests
        else:
            require(len(digests)==len(original),'different prefix schedule')
            changed = set()
            for a,b in zip(original,digests):
                require(a['topic']==b['topic'] and a['ns']==b['ns'],'header changed')
                if a['digest']!=b['digest']:
                    require(int(a['ns'])>cutoff, 'different sensor prefix')
                    changed.add(a['topic'])
            require(changed==set(TOPICS), 'some sensor suffixes unchanged')
        evidence.append((streams,[(x['event'],x['solved'],x['blocked']) for x in events[:len(keys)]]))
    require(evidence[0]==evidence[1],'suffix changed prior outputs')
    return dict(prefix=len(keys),equal=True,changed=list(TOPICS))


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
    if STAGES[group]:
        config['saif']['recovery'] = dict(mode='shadow' if group=='S' else 'active',stage=STAGES[group])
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
        proc = subprocess.Popen(['roslaunch','--skip-log-check']+args,stdout=log,stderr=subprocess.STDOUT)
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
            for path in inputs().values():
                if path.suffix=='.so':
                    require(f' {path}\n' in libs,'incorrect library: '+path.name)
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
                    if suffix and ns-first_ns>12000000000:
                        change_suffix(k,m)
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


def compare(rows):
    require(set(rows)=={f'{g}-{i}' for g in STAGES for i in (1,2)},'missing/repeated trial')
    bad = {}
    for key,row in rows.items():
        baseline = rows['B-'+key[-1]]
        worse = [k for k in ('ax_95','ax_150','rpe1_rmse_m','rpe20_rmse_m') if row[k]>baseline[k]]
        if worse:
            bad[key] = worse
    effects = {f'{a}-{b}-{i}':rows[f'{b}-{i}']['ate_rmse_m']-rows[f'{a}-{i}']['ate_rmse_m']
               for a,b in [('B0','B'),('B','S'),('B','G'),('G','V'),('V','I'),('I','J')] for i in (1,2)}
    return dict(independent_sequences=1,regressions=bad,delta_m=effects)


def independent_score(ref,traj):
    # Horn's quaternion eigenproblem, with integer bracket search independent of np.interp.
    from scipy.spatial.transform import Rotation
    ts,p,_ = ref
    t,x,_ = traj
    keep = (ts>=t[0])&(ts<=t[-1])
    q = ts[keep]
    i = np.clip(np.searchsorted(t,q),1,len(t)-1)
    u = ((q-t[i-1])/(t[i]-t[i-1]))[:,None]
    x = x[i-1]+u*(x[i]-x[i-1])
    y = p[keep]
    a,b = x-x.mean(0), y-y.mean(0)
    H = a.T@b
    v = np.array([H[1,2]-H[2,1],H[2,0]-H[0,2],H[0,1]-H[1,0]])
    K = np.zeros((4,4))
    K[:3,:3] = H+H.T-np.eye(3)*np.trace(H)
    K[3,:3] = K[:3,3] = v
    K[3,3] = np.trace(H)
    R = Rotation.from_quat(np.linalg.eigh(K)[1][:,-1])
    check_rmse = float(np.sqrt(np.mean(((R.apply(a)-b)**2).sum(axis=1))))
    elapsed = (q-ts[0])*1e-9
    norm = lambda a:np.linalg.norm(a[99:]-a[:-99],axis=1)
    length = norm(y)
    err = norm(x)-length
    selected = []
    result = dict(rmse_check=check_rmse)
    for start,end in ((95,125),(150,185)):
        ids = np.where((elapsed[:-99]>=start)&(elapsed[99:]<=end)&(length>=5.))[0]
        require(len(ids)>0, 'no chord support')
        selected.extend(ids)
        result[f'chord_{start}'] = float(np.sqrt(np.mean(err[ids]**2)))
    require(len(set(selected+list(np.array(selected)+99)))==2*len(selected),'shared chord ends')
    return dict(result,pairs=len(selected),chord_rmse=float(np.sqrt(np.mean(err[selected]**2))))


def read_table(path):
    import csv
    with path.open() as f:
        return list(csv.DictReader(f))


def timing(out,obs,commits):
    items = read_table(out/'delivery.csv')
    need = np.array([int(row['header_ns']) for row in commits], dtype=np.int64)
    t = np.array([int(row['source_ns']) for row in obs])
    require(len(need)==len(t) and np.max(np.abs(t-need))<1000, 'commit/pose mismatch')
    ready,actual = np.zeros_like(t),np.zeros_like(t)
    require(np.all(np.diff([int(x['sent_ns']) for x in items])>0),'delivery order changed')
    log = (out/'launch.log').read_text(errors='replace')
    offset = int(items[0]['plan_ns'])-int(items[0]['header_ns'])
    for topic,n,name in zip(TOPICS,(2800,55957,2777),('camera','imu','lidar')):
        rows = [x for x in items if x['topic']==topic]
        require(len(rows)==n,'input count')
        data = lambda k:np.array([int(x[k]) for x in rows], dtype=np.int64)
        plans = data('plan_ns')
        stamps = data('header_ns')
        fnv = 14695981039346656037
        for stamp in stamps:
            fnv = (fnv ^ int(stamp))*1099511628211 & ((1<<64)-1)
        evidence = f'{name} count={n} first_ns={stamps[0]} last_ns={stamps[-1]} stamp_hash={fnv}'
        require(evidence in log and np.all(plans-stamps==offset), 'sensor delivery mismatch')
        require(np.all(np.diff(plans)>0) 
                and np.all(data('sent_ns')>=plans),'schedule mismatch')
        j = np.searchsorted(np.maximum.accumulate(data('coverage_ns')),need)
        require(np.max(j)<n and (topic!=TOPICS[0] or np.all(data('header_ns')[j]==need)), 'missing support')
        if name!='lidar':
            require(np.array_equal(data('coverage_ns'),stamps),'incorrect IMU/camera coverage')
        else:
            require(np.all((data('coverage_ns')-stamps>0)&(data('coverage_ns')-stamps<200000000)),
                    'invalid scan coverage')
        if name=='imu':
            imu_boundary = stamps[j]
            for commit,end in zip(commits,j):
                digest = 0
                for stamp in stamps[end-int(commit['imu_count']):end+1]:
                    digest = ((digest*1099511628211)^int(stamp)) & ((1<<64)-1)
                require(digest==int(commit['imu_hash']),'IMU window changed')
        ready = np.maximum(ready,plans[j])
        actual = np.maximum(actual,data('sent_ns')[j])
    require(np.all(actual<=[x['received'] for x in obs]),'pose before final input')
    if (out/'recovery_events.csv').exists():
        for e,at,imu in zip(read_table(out/'recovery_events.csv'),actual,imu_boundary):
            require(0<at<=int(e['start_ns']) and int(e['imu_ns'])==imu,'incorrect inertial cut or start')
    return latency(ready, [x['received'] for x in obs])


def same_poses(a,b,tol=1.e-8):
    norm = lambda x:np.linalg.norm(x,axis=1)
    q,p = a[:,3:],b[:,3:]
    # tf2 may choose the opposite sign on reconstructing q from the rotation matrix.
    return (norm(a[:,:3]-b[:,:3]).max()<=tol and
            np.minimum(norm(q-p),norm(q+p)).max()<=2*np.sin(tol/4))


def bind_states(trace,count):
    state,channels = None,set()
    expected = {ODOM,'/tf'}
    n = 0
    keys = ('state_seq','generation','session','epoch','base_ns','valid','pending','continuous')
    for row in trace:
        if row['kind']=='state':
            require(not n or channels==expected,'incomplete prior state')
            n += 1
            require(row['state_seq']==row['generation']==n and row['valid'] and not row['pending']
                    and row['continuous'] and row['epoch']==0, 'broken state sequence')
            state,channels = row,set()
        elif row['kind']=='publish':
            require(state and all(state[k]==row[k] for k in keys) and row['source_ns']==state['base_ns'],
                    'publication without matching commit')
            if row['topic'] in expected:
                require(row['topic'] not in channels,'duplicate publication')
                channels.add(row['topic'])
    require(n==count and channels==expected,'missing state or publication')


def verify_payload(row):
    import struct
    payload = struct.pack('<3I',0,*divmod(row['source_ns'],10**9))
    payload += struct.pack('<I11sI10s7d',11,b'camera_init',10,b'aft_mapped',*row['pose'])
    if row['topic']==ODOM:
        # Odometry twist and its covariance are zero in this publisher.
        payload += struct.pack('<36d',*row['cov'])+bytes(42*8)
    else:
        require(row['topic']=='/tf' and not row['cov'],'unexpected observer topic')
    require(hashlib.sha256(payload).hexdigest()==row['digest'],'payload does not match recorded digest')


def trial(out,reference,baseline=None):
    from evaluate_hawkins import score
    from scipy.spatial.transform import Rotation
    required = {'observer.jsonl','delivery.csv','params.yaml','config.yaml','manifest.json',
                'pose_validity.jsonl','handshake.json','observations.csv','launch.log'}
    if not out.name.startswith('B0-'):
        required.add('runtime.json')
    if STAGES[out.name.split('-')[0]]:
        required.update(('recovery_events.csv','recovery_sources.csv'))
    validate_seal(out,required)
    meta = json.loads((out/'manifest.json').read_text())
    session = meta['session']
    require(out.name.split('-')[0]==meta['group'],'group mismatch')
    handshake = json.loads((out/'handshake.json').read_text())
    require(handshake==dict(session=session,counts={ODOM:2756,'/tf':2756}), 'observer not drained')
    read = lambda path:[json.loads(line) for line in (out/path).read_text().splitlines()]
    trace,observed = read('pose_validity.jsonl'),read('observer.jsonl')
    bind_states(trace,2756)
    pubs = [x for x in trace if x['kind']=='publish']
    require(trace[0]['kind']=='begin' and all(x['session']==session for x in trace)
            and trace[-1]==dict(kind='end',session=session,dropped=0,publications=len(pubs)),
            'incomplete mapper ledger')
    for x in observed:
        verify_payload(x)
    require(all(x['publication_id']==i+1 for i,x in enumerate(pubs)), 'nonsequential publication ledger')
    require(all(x['valid'] and not x['pending'] and x['continuous'] and x['base_ns']==x['source_ns']
                and x['generation']==x['state_seq']==x['stream_seq'] and x['output']=='estimate'
                for x in pubs if x['topic'] in (ODOM,'/tf')), 'unexpected state generation')
    streams = {}
    for topic in (ODOM,'/tf'):
        streams[topic] = [x for x in observed if x['topic']==topic]
        check_stream([x for x in pubs if x['topic']==topic],streams[topic])
    obs = streams[ODOM]
    require(all(p['source_ns']==q['source_ns'] for p,q in zip(obs,streams['/tf']))
            and same_poses(*(np.array([p['pose'] for p in stream]) for stream in streams.values()),tol=1e-12), 'TF mismatch')
    commits = read_table(out/'observations.csv')
    clock = np.array([x['source_ns'] for x in obs])
    poses = np.array([x['pose'] for x in obs])
    cov = np.array([x['cov'] for x in obs])
    admission = [(x['solved'],x['admitted'],x['reason']) for x in commits]
    if baseline is not None:
        require(np.array_equal(clock,baseline[0]),'B0 event clock changed')
    traj = (clock,poses[:,:3],Rotation.from_quat(poses[:,3:]))
    scores = score(reference,traj)
    cross = independent_score(reference,traj)
    require(cross['pairs']==125 and abs(cross['rmse_check']-scores['ate_rmse_m'])<=1e-6,'independent scoring')
    lag = timing(out,obs,commits)
    if STAGES[meta['group']]:
        events = read_table(out/'recovery_events.csv')
        require(len(events)==len(commits) and all(
            x['event']==y['header_ns'] and x['blocked']!=y['admitted'] and
            int(x['attempted'])<=128 and int(x['selected'])<=24 and int(x['refs'])<=5 and
            int(x['start_ns'])<=int(x['commit_ns'])<=o['received']
            for x,y,o in zip(events,commits,obs)), 'map, event, budget or time mismatch')
        from collections import Counter
        scores.update({k:sum(int(x[k]) for x in events)
                       for k in ('laser','visual','selected','conflicts')})
        scores['reasons'] = dict(Counter(x['result'] for x in events))
        import csv
        with (out/'recovery_sources.csv').open() as stream:
            roles = {role:set() for role in ('visual','selected')}
            for row in csv.DictReader(stream):
                require(int(row['index'])%3==1,'recovery used ordinary or held-out source')
                if row['role'] in roles:
                    roles[row['role']].add((row['event'],row['source']))
        scores['selected_visual'] = len(roles['visual'])
        scores['selected_laser'] = len(roles['selected'])
        require(sum(map(len,roles.values()))==scores['selected'],'selection count mismatch')
    return dict(scores,**cross,**lag,accuracy=target(scores['ate_rmse_m']),
                admitted=sum(a[1]=='1' for a in admission)),(clock,poses,cov,admission)


def validate_seal(out,required):
    sealed = json.loads((out/'sealed.json').read_text())
    require(required<=set(sealed) and all(sha(out/k)==v for k,v in sealed.items()),
            f'{out.name}: incomplete or modified output')


def parity(a,b):
    n = np.linalg.norm(a[2],axis=1)
    return (np.array_equal(a[0],b[0]) and same_poses(a[1],b[1]) and
            np.all(np.linalg.norm(a[2]-b[2],axis=1)<=np.where(n>0,n*1.e-6,1.e-12))
            and a[3]==b[3])


def registered_parameters(root,out,group):
    ref = root/('B0' if group=='B0' else 'new')
    require(sha(ref/'manifest.json')==(ref/'manifest.sha256').read_text(),'freeze changed')
    frozen = json.loads((ref/'manifest.json').read_text())
    meta = json.loads((out/'manifest.json').read_text())
    require(all(meta[k]==frozen[k] for k in ('inputs','clock','paths')),'manifest mismatch')
    params = yaml.safe_load((out/'params.yaml').read_text())
    def take(k):
        return params.pop('/laserMapping/'+k)
    require(take('evaluation/output_dir')==str(out) and take('evaluation/pose_validity_session')==
            take('evo/seq_name')==meta['session'], 'trial/session mismatch')
    if STAGES[group]:
        require(take('saif/recovery/stage')==STAGES[group] and
                take('saif/recovery/mode')==('shadow' if group=='S' else 'active'),'stage mismatch')
    require(params.get('/laserMapping/common/direct_bag_path')=='' and
            params.get('/laserMapping/evaluation/record_observations') is True,'incorrect input mode')
    return params


def verify(root,groups,report=None):
    from evaluate_hawkins import load
    path = ROOT/'dataset/Long_Corridor_Rosbag/ground_truth_path.csv'
    require(sha(path)=='e4b6d79ac500d517dbb88c8933df31ca6b0bffb2fdf5e5988456be81f7280b64','reference changed')
    ref = load(path,True)
    rows,controls,equivalent,params = {},{},{},None
    for group in groups:
        for i in (1,2):
            key = f'{group}-{i}'
            out = root/'runs'/key
            actual = registered_parameters(root,out,group)
            if params is None:
                params = actual
            require(params==actual,'non-ablation parameter changed')
            scores,data = trial(out,ref,controls.get('B0-1'))
            if group in ('B0','B','S'):
                controls[key] = data
                pair = {'B0':'B0-1','B':f'B0-{i}','S':f'B-{i}'}[group]
                equivalent[key] = parity(controls[pair],data)
            rows[key] = scores
            print(key,json.dumps(scores),flush=True)
    result = dict(rows=rows,equivalent=equivalent)
    if len(groups)==len(STAGES):
        prefix = prefix_evidence(root)
        require(prefix==json.loads((root/'causality/check.json').read_text()),'prefix proof changed')
        require(prefix['equal'] and prefix['prefix']>=50 and prefix['changed']==list(TOPICS),'no prefix proof')
        result['prefix'] = prefix
        from hawkins_geometry_audit import audit
        geometry = audit(root/'B0',root/'runs')
        comparison = compare(rows)
        achieved = all(rows[key]['passed'] and rows[key]['accuracy'] for key in ('J-1','J-2'))
        excitation = all(row['selected_laser']>0 and (key.startswith('G-') or row['selected_visual']>0)
                         for key,row in rows.items() if STAGES[key.split('-')[0]])
        recommend = (achieved and all(equivalent.values()) and excitation and
                     not any(k.startswith('J-') for k in comparison['regressions'])
                     and geometry['diagnostic_available'] and
                     not any(leg['conflict'] for leg in geometry['legs'].values()))
        result.update(comparison,geometry=geometry,realtime_target=achieved,
                      recommend_default=recommend,excitation=excitation)
        print(json.dumps(comparison), 'target', achieved,'recommend_default',recommend)
    if report:
        dump(report,result)
    return result


def run_group(root,group,attempt):
    for trial_id in ([attempt] if attempt else [1,2]):
        print('Starting',group,trial_id,flush=True)
        cmd = ['/usr/bin/python3','-B',str(PKG/'tests/run_ros_test.py'),'--timeout','420','--',
               '/usr/bin/python3','-B',str(Path(__file__).resolve()),'worker','--group',group,
               '--trial',str(trial_id),'--root',str(root)]
        subprocess.run(cmd,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4'),check=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action',choices=['freeze','capture','worker','matrix','verify','prefix','prefix-worker'])
    parser.add_argument('--root',type=Path,default=BASE)
    parser.add_argument('--group',choices=STAGES,default='B0')
    parser.add_argument('--trial',type=int,choices=(1,2))
    parser.add_argument('--report',type=Path)
    args = parser.parse_args()
    root = args.root.resolve()
    base = root/('B0' if args.group=='B0' else 'new')
    if args.action=='freeze':
        return freeze(base,inputs())
    if args.action=='verify':
        return verify(root,list(STAGES)[:list(STAGES).index(args.group)+1],args.report)
    if args.action=='prefix':
        return prefix_test(root)
    if args.action=='prefix-worker':
        variant = args.trial-1
        out = root/'causality'/str(variant)
        info = check(root/'new',inputs())
        capture(out,'J',dict(info,suffix=variant),suffix=variant)
        check(root/'new',inputs())
        return dump(out/'sealed.json',{p.name:sha(p) for p in out.iterdir() if p.is_file()})
    if args.action=='matrix':
        require(prefix_evidence(root)==json.loads((root/'causality/check.json').read_text()),'run prefix first')
        for n in (1,2):
            validate_seal(root/'runs'/f'B0-{n}',{'observer.jsonl','params.yaml','manifest.json'})
        for group in list(STAGES)[1:]:
            run_group(root,group,None)
        return
    if args.action=='worker':
        out = root/'runs'/f'{args.group}-{args.trial}'
        info = check(base,inputs())
        if args.group!='B0':
            b0 = json.loads((root/'B0/manifest.json').read_text())
            require(all(info['inputs'][k]==b0['inputs'][k] for k in ('raw','bag','mask','config'))
                    and b0['clock']==info['clock'],'new trials have different inputs')
        capture(out,args.group,info)
        check(base,inputs())
        dump(out/'sealed.json',{p.name:sha(p) for p in out.iterdir() if p.is_file()})
        return
    run_group(root,args.group,args.trial)


if __name__=='__main__':
    main()
