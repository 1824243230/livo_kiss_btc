#!/usr/bin/python3
"""Hawkins-only comparison harness. No reference trajectory in the sensor workers."""
import argparse
import csv
import os
import platform
import subprocess
import time
import tempfile
from concurrent.futures import ThreadPoolExecutor
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CHANGE = 'improve-observability-and-offline-mapping'
LOCK = ROOT / 'openspec/changes' / CHANGE / 'hawkins-inputs.sha256'
if not LOCK.is_file():
    # A dated archive retains exactly the same input contract.
    archives = list((ROOT/'openspec/changes/archive').glob('*-'+CHANGE+'/hawkins-inputs.sha256'))
    if len(archives) == 1:
        LOCK = archives[0]

T0 = 1517157219794140100
TURN = 1517157350904154062
NS = 10**9
TRIALS = {'static_0': [189.80595,40,False], 'motion_155': [155,40,True],
          'motion_205': [205,40,True], 'motion_239': [239,40,True]}
MAP_FILES = {'input/outbound.bag','input/outbound.json','input/valid_mask.png',
             'sensor.yaml','camera.yaml'}
RIG = 'hawkins_vlp16_mei'


def require(condition, msg):
    if not condition:
        raise ValueError(msg)


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text())


def save(path, obj):
    with path.open('x') as out:
        json.dump(obj, out, ensure_ascii=False, indent=2, allow_nan=False)
        out.write('\n')


def new_run(path):
    path = Path(path).absolute()
    path.mkdir(parents=True, exist_ok=False)
    return path.resolve()


def lock_inputs(root, expected):
    root = root.resolve()
    checked = {}
    for name, sha in expected.items():
        p = root/name
        require(not Path(name).is_absolute() and '..' not in Path(name).parts and
                p.resolve() == p and p.is_file(), 'invalid source path '+name)
        require(digest(p) == sha, 'input hash mismatch '+name)
        checked[name] = {'path':str(p), 'sha256':sha}
    return checked


def mapping_manifest(records):
    require(set(records) == MAP_FILES, 'unexpected or missing mapping input')
    base = Path(records['sensor.yaml']['path']).parent
    for name, item in records.items():
        require(Path(item['path']) == base/name, 'input alias '+name)
    sensor = yaml.safe_load((base/'sensor.yaml').read_text())
    require(sensor['common']['direct_bag_path'] == '' and
            Path(sensor['common']['image_valid_mask']) == base/'input/valid_mask.png',
            'sensor configuration points outside frozen mapping inputs')
    return dict(input=records, stop_ns=TURN, calibration_id=RIG)


def check_window(first, last, start, stop):
    require(start <= first <= last < stop, 'sample crosses frozen boundary')


def check_slices(folder, plans):
    require(plans == {**TRIALS, 'return':[134,145.12,False]}, 'trial roster changed')
    for name, (offset, duration, motion) in plans.items():
        meta = read(folder/'input'/(name+'.json'))
        start = T0 + round(offset*NS)
        stop = start + round(duration*NS)
        require(start > TURN and meta['turn'] == TURN and meta['t0'] == T0 and
                meta['requested_ns'] == [start,stop-1] and type(motion) is bool, name)
        check_window(*meta['recorded_ns'], start, stop)
    return len(TRIALS)


def audit_outbound(folder):
    import rosbag
    stats = read(folder/'input/outbound.json')
    require(stats['turn'] == TURN and stats['requested_ns']==[0,TURN-1], 'outbound interval')
    counts = Counter()
    previous = {}
    latest_point = latest_imu = -1
    points = 0
    with rosbag.Bag(str(folder/'input/outbound.bag')) as bag:
        for topic, msg, t in bag.read_messages():
            stamp = msg.header.stamp.to_nsec()
            require(stamp == t.to_nsec() and stamp>previous.get(topic,-1), 'clock '+topic)
            check_window(stamp,stamp,0,TURN)
            previous[topic] = stamp
            counts[topic] += 1
            if topic == '/imu/data':
                latest_imu = stamp
            if topic != '/velodyne_points':
                continue
            field = next(f for f in msg.fields if f.name == 'time')
            require(field.datatype == 7 and not msg.is_bigendian and msg.height == 1, 'point clock format')
            times = np.ndarray((msg.width,), dtype='<f4', buffer=msg.data, offset=field.offset,
                               strides=(msg.point_step,))
            require(len(times) and np.isfinite(times).all() and times.min()>=0, 'point clock')
            last = stamp+round(float(times.max())*NS)
            check_window(stamp,last,0,TURN)
            latest_point = max(last,latest_point)
            points += msg.width
    require(dict(counts)==stats['count']=={'/imu/data':26328,'/velodyne_points':1307,
                                           '/camera_1/image_rect':1319}, 'input counts')
    return dict(counts=dict(counts), points=points, latest_point_ns=latest_point,
                latest_imu_ns=latest_imu, edge_gap_ns=latest_point-latest_imu)


def freeze(folder, mapping_only=False):
    expected = dict(line.split('  ',1)[::-1] for line in LOCK.read_text().splitlines())
    require(len(expected)==20, 'incomplete baseline lock')
    if mapping_only:
        expected = {k:v for k,v in expected.items() if k.startswith('validation/hawkins_v2/')
                    and k.split('/',2)[2] in MAP_FILES}
    records = lock_inputs(ROOT,expected)
    subset = {name:records['validation/hawkins_v2/'+name] for name in MAP_FILES}
    manifest = mapping_manifest(subset)
    manifest['audit'] = audit_outbound(HERE)
    save(folder/'mapping_inputs.json', manifest)
    if not mapping_only:
        check_slices(HERE,read(HERE/'plans.json'))
        save(folder/'frozen.json',records)
    return manifest



FRONTS = ('A','Btheta','B')
MAPS = (*FRONTS,'C')
OLD = ROOT/'src/sa_livo/config/hawkins_localization.yaml'
LIB = ROOT/'devel/lib'
THREADS = dict(OMP_NUM_THREADS='4',OPENBLAS_NUM_THREADS='1')
ROS = [sys.executable, str(ROOT/'src/sa_livo/tests/run_ros_test.py'), '--timeout','1000','--']


def version():
    files = [HERE/k for k in ('run_comparison.py','localize.py','online_probe.py','verify.py',
                               'score_runs.py','score_loop.py')]
    files += [ROOT/'scripts'/k for k in ('ncd_common.py','ncd_medium.py','ncd_replay.py',
                                          'ncd_easy.py','evaluate_ncd.py','audit_sensor_input.py')]
    if (LIB/'sa_livo/build_map_index').is_file():
        files.append(LIB/'sa_livo/build_map_index')
    files += [LIB/'sa_livo/fastlivo_mapping', LIB/'sa_livo/offline_mapping',
              *sorted(LIB.glob('lib*.so')),LOCK,ROOT/'src/sa_livo/config/localization.yaml']
    return {str(p.relative_to(ROOT)):digest(p) for p in files}


def command(log, args):
    print(time.strftime('%T'), log, flush=True)
    with log.open('x') as stream:
        rc = subprocess.call(args,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT)
    save(log.with_suffix('.command.json'),dict(argv=args,exit=rc))
    require(rc==0, f'exit {rc}: {log}')


def sensor_for(variant):
    require(variant in FRONTS, 'unexpected variant')
    cfg=yaml.safe_load((HERE/'sensor.yaml').read_text())
    cfg['evaluation']['record_observations']=True
    cfg['saif']['observability_en']=variant!='A'
    cfg.setdefault('sa_vio',{})['local_quality_en']=variant=='B'
    return cfg


def launch(folder, bag, seq, loop=True, profile=None):
    from evaluate_ncd import effective
    cmd = ['roslaunch','sa_livo','mapping_livo_loop.launch',
           'params_file:='+str(folder/'sensor.yaml'),'camera_params_file:='+str(HERE/'camera.yaml'),
           'direct_bag_path:='+str(bag),'output_dir:='+str(folder/'mapping'),
           'loop_enabled:='+str(loop).lower(),'seq_name:='+seq,'calibration_id:='+RIG]
    if profile:
        cmd.append('loop_profile_file:='+str(profile))
    save(folder/'params.json',effective(cmd))
    command(folder/'mapping.log',ROS+cmd)
    require('[ DIRECT BAG ] finished:' in (folder/'mapping.log').read_text(errors='replace'),
            'did not finish '+str(folder))
    if loop:
        require(read(folder/'mapping/backend_summary.json')['finished'], 'backend incomplete')


def mapping(folder, source):
    cfg = sensor_for(folder.name)
    (folder/'sensor.yaml').write_text(yaml.safe_dump(cfg))
    bag = Path(source['input']['input/outbound.bag']['path'])
    require(bag==HERE/'input/outbound.bag' and
            digest(bag)==source['input']['input/outbound.bag']['sha256'], 'outbound mismatch')
    launch(folder,bag,'hawkins_outbound')


def offline_manifest(run):
    files = dict(bag=HERE/'input/outbound.bag',camera=HERE/'camera.yaml',mask=HERE/'input/valid_mask.png',
                 sensor=run/'B/sensor.yaml',trajectory=run/'B/mapping/raw_trajectory.tum',
                 observations=run/'B/mapping/observations.csv')
    require(yaml.safe_load(files['sensor'].read_text())==sensor_for('B'), 'offline initial config')
    return dict(stop_ns=TURN, calibration_id=RIG, sha256={k:digest(v) for k,v in files.items()},
                **{k:str(v) for k,v in files.items()})


def optimize(run):
    out = new_run(run/'C')
    manifest=offline_manifest(run)
    save(out/'manifest.json',manifest)
    cmd=[str(LIB/'sa_livo/offline_mapping'),'--manifest',str(out/'manifest.json')]
    command(out/'inspect.log',cmd+['--inspect'])
    command(out/'solve.log',['/usr/bin/time','-f','%e %M','-o',str(out/'resources.txt')]+
            cmd+['--output',str(out/'mapping')])
    require(manifest==offline_manifest(run), 'B changed during solve')
    require(digest(out/'mapping/raw_trajectory.tum')==manifest['sha256']['trajectory'], 'initial trajectory')
    verify_offline(out/'mapping',manifest)


def verify_offline(mapping, manifest):
    info=yaml.safe_load((mapping/'offline_summary.yaml').read_text())
    expected={'raw_trajectory.tum','optimized_trajectory.tum','optimized_map.pcd','optimized_map.pcd.yaml',
              'keyframes.csv','tracks.csv','coverage.csv','scan_coverage.csv','uncertainty.csv','duplicates.csv'}
    require(info['complete'] and info['calibration_id']==RIG and info['stop_ns']==TURN and
            info['input_sha256']==manifest['sha256'] and set(info['sha256'])==expected and
            info['input_points']==sum(info[k] for k in ('used_points','unsupported_points',
                'restricted_points','invalid_points')),'offline provenance or coverage mismatch')
    for item in expected:
        require((mapping/item).resolve()==mapping/item and
                info['sha256'][item]==digest(mapping/item),'offline artifact changed '+item)
    return info


def validate_binding(path, spec, name):
    from ncd_common import map_identity
    folder=path.parent
    require(path.name=='binding.json' and path.is_absolute() and folder.resolve()==folder, 'binding')
    require(name in TRIALS and spec['trials']==TRIALS, 'unexpected trial')
    prior=Path(spec['prior'])
    if folder.name in MAPS:
        require(prior == folder/'mapping/optimized_map.pcd', 'only outbound maps can be priors')
        profile=OLD
    else:
        prior, profile=check_pair(folder, spec)
    require(prior==prior.resolve() and profile==profile.resolve(), 'map/profile alias')
    require(spec['profile_sha256']==digest(profile) and spec['bag_sha256'][name]==
            digest(HERE/'input'/(name+'.bag')), 'trial input changed')
    map_identity(prior,RIG,spec['map'])
    return prior,folder/'localization'/name,profile


def localize(folder, prior, profile, **extra):
    from ncd_common import map_identity
    spec=dict(prior=str(prior),map=map_identity(prior,RIG),profile_sha256=digest(profile),
              trials=TRIALS,bag_sha256={k:digest(HERE/'input'/(k+'.bag')) for k in TRIALS},**extra)
    save(folder/'binding.json',spec)
    (folder/'localization').mkdir()
    def capture(name):
        try:
            command(folder/(name+'.log'), ROS+[sys.executable,str(HERE/'localize.py'),name,
                                               '--binding',str(folder/'binding.json')])
        except Exception as exc:
            return str(exc)
    with ThreadPoolExecutor(max_workers=4) as pool:
        return [e for e in pool.map(capture,TRIALS) if e]


def p0(run, manifest):
    failures = []
    for group in FRONTS:
        folder = new_run(run/group)
        mapping(folder, manifest)
    try:
        optimize(run)
    except Exception as exc:
        failures.append('C '+repr(exc))
    def measure(group):
        folder=run/group
        try:
            command(folder/'online.log', ROS+[sys.executable,str(HERE/'online_probe.py'),'--sensor',
                    str(folder/'sensor.yaml'),'--out',str(folder/'online')])
        except Exception as exc:
            return group+' online '+repr(exc)
    # Each observer and each rosbag player have their own ROS master.
    with ThreadPoolExecutor(max_workers=len(FRONTS)) as pool:
        failures.extend(x for x in pool.map(measure,FRONTS) if x)
    for group in MAPS:
        folder=run/group
        try:
            failures.extend(localize(folder,folder/'mapping/optimized_map.pcd',OLD))
        except Exception as exc:
            failures.append(group+' localization '+repr(exc))
    return failures

def parameter_signature(params):
    # Output paths, map identity and trial-dependent switches are verified separately.
    return {k:v for k,v in params.items() if k not in {
        '/laserMapping/evaluation/output_dir','/laserMapping/localization/map_path',
        '/laserMapping/localization/metadata_path','/laserMapping/evo/seq_name',
        '/laserMapping/localization/motion_query','/laserMapping/saif/observability_en',
        '/laserMapping/sa_vio/local_quality_en','/laserMapping/localization/multi_hypothesis_en',
        '/laserMapping/localization/full_scan_quality_en'}}


def trial_scores(folder,truth,prior,auditing):
    import verify
    from score_runs import score_loc
    spec=read(folder/'binding.json')
    results={}
    params_shared=None
    for name,(start,duration,motion) in TRIALS.items():
        pcd,path,_=validate_binding(folder/'binding.json',spec,name)
        req=read(path/'request.json')
        params=read(path/'params.json')
        prefix='/laserMapping/localization/'
        require(params[prefix+'map_path']==str(pcd) and params[prefix+'metadata_path']==str(pcd)+'.yaml'
                and params['/laserMapping/evaluation/output_dir']==str(path)
                and params[prefix+'motion_query']==motion and req['offset']==0 and req['start_s']==start
                and req['bag_sha256']==spec['bag_sha256'][name] and params['/use_sim_time']
                and params.get(prefix+'multi_hypothesis_en',False)==(folder.name in ('D_search','D'))
                and params.get(prefix+'full_scan_quality_en',False)==(folder.name=='D'),
                'wrong trial parameters '+str(path))
        sig=parameter_signature(params)
        if folder.name in PAIRED:
            require(params[prefix+'map_index_path']==str(folder.parent/'outbound.idx'),
                    'map index changed')
        require(params_shared in (None,sig), 'localization parameters differ')
        params_shared=sig
        result=score_loc(path,truth,prior,spec['map'])
        results[name]=result
        if not auditing:
            # A separate subscriber may receive a packet that the estimator
            # missed. Fail the comparison before sealing an unpaired capture.
            require(result['counts_match'] and verify.streams(path/'launch.log')==
                    verify.sensor.read_observer(path/'events.jsonl'), 'mapper input mismatch '+str(path))
        if auditing:
            inverse=(np.linalg.inv(prior.transform),prior.poses,prior.reference)
            verify.check_trial(folder,name,TRIALS[name],result,truth,TOPICS,inverse,HERE)
    return dict(trials=results,parameters=params_shared,map=spec['map'],
                passed=sum(v['metrics']['verdict']=='PASS' for v in results.values()),denominator=4,
                coverage95=all(v['metrics']['valid_coverage']>=.95 for v in results.values()))


TOPICS=dict(lidar='/velodyne_points',camera='/camera_1/image_rect',imu='/imu/data')


def check_front(folder, truth):
    import verify, online_probe
    cfg=sensor_for(folder.name)
    params=read(folder/'params.json')
    for name in ('sensor.yaml','online/sensor.yaml'):
        require(yaml.safe_load((folder/name).read_text())==cfg, 'modified sensor '+str(folder))
    for group,flag in [('saif','observability_en'),('sa_vio','local_quality_en'),
                        ('evaluation','record_observations')]:
        require(params['/laserMapping/'+group+'/'+flag] == cfg[group][flag] ==
                read(folder/'online/params.json')[group][flag], 'effective switch '+flag)
    require(params['/laserMapping/common/direct_bag_path']==str(HERE/'input/outbound.bag') and
            params['/laserMapping/evaluation/output_dir']==str(folder/'mapping') and
            params['/laserMapping/loop_closure/enabled'], 'mapping configuration')
    data=verify.streams(folder/'mapping.log')
    verify.check_slice(HERE,'outbound',data,TOPICS,truth,(0,TURN-1))
    online=folder/'online'
    saved=read(online/'metrics.json')
    for key,value in saved.pop('sha256').items():
        require(value==digest(online/key),'online changed '+key)
    verify.same(saved,online_probe.recompute(online),'online')
    with (folder/'mapping/observations.csv').open() as records:
        rows=list(csv.DictReader(records))
    require(rows and all(r['calibration_id']==RIG and
            int(r['stamp_ns'])==int(r['header_ns'])+int(r['correction_ns'])<TURN for r in rows),
            'observation time or extrinsic mismatch')
    require(len(rows)==read(folder/'mapping/backend_summary.json')['frames'],'observation coverage')
    trace=dict(frames=len(rows),rank=dict(Counter(r['rank'] for r in rows)),
               admission=dict(Counter(r['reason'] for r in rows)),
               admitted=sum(int(r['admitted']) for r in rows))
    return dict(inputs=data,params=parameter_signature(params),timing=saved,trace=trace,
                backend=read(folder/'mapping/backend_summary.json'))


def score_p0(run, truth, auditing):
    from score_runs import Outbound, c, map_details, compare_maps
    maps,front,location={},{},{}
    history=HERE/'outbound/mapping/raw_trajectory.tum'
    expected=list(map(int,c.read_tum(history).times))
    for group in MAPS:
        folder=run/group
        raw=folder/'mapping/raw_trajectory.tum'
        if group in FRONTS:
            row=check_front(folder,truth)
            front[group]=row
            for key in ('inputs','params'):
                require(row[key]==front['A'][key],key+' differ '+group)
            budget=row['timing']
            row['budget_met']=(budget['p95_ms']<100 and not budget['sustained_growth'] and
                               budget['dropped_frames']<=front['A']['timing']['dropped_frames'])
        else:
            manifest=read(folder/'manifest.json')
            require(manifest==offline_manifest(run) and digest(raw)==manifest['sha256']['trajectory'],
                    'B to C mismatch')
            info=verify_offline(folder/'mapping', manifest)
            require(info['version']==read(folder/'binding.json')['map']['version'],'offline version mismatch')
        prior=Outbound(folder/'mapping/optimized_trajectory.tum',truth)
        maps[group]=map_details(prior,truth,expected)
        maps[group]['raw_sha256']=digest(raw)
        maps[group]['raw_frames']=len(c.read_tum(raw).times)
        location[group]=trial_scores(folder,truth,prior,auditing)
        require(location[group]['parameters']==location['A']['parameters'],'changed old localizer')
    comparisons=compare_maps(maps,expected)
    elapsed,peak=(run/'C/resources.txt').read_text().strip().split()
    resources=dict(elapsed_s=float(elapsed),peak_kib=int(peak),
                   bytes=sum(p.stat().st_size for p in (run/'C/mapping').rglob('*') if p.is_file()))
    return dict(front=front,maps=maps,comparisons=comparisons,resources=resources,offline=info,
                localization=location,
                historical_raw_equal=maps['A']['raw_sha256']==digest(history),
                offline_gain=comparisons['B->C']['improved'],
                map_gain=comparisons['A->C']['improved'],
                performance_met=(comparisons['A->C']['improved'] and comparisons['B->C']['improved']
                                 and front['B']['budget_met'] and location['C']['passed']==4))


def score(run, auditing):
    from score_loop import Reference, REFERENCE
    truth=Reference(REFERENCE)
    require(truth.times[0]==T0 and truth.split==TURN,'reference boundary')
    stage=read(run/'protocol.json')['stage']
    details=(score_p0 if stage=='p0' else score_p1)(run, truth, auditing)
    return dict(stage=stage,scope='Hawkins Long Corridor, single recording only. Generalization untested.',
                rigid_body='Reference body assumed coincident with IMU. No independent extrinsic.',
                reference_sha256=digest(REFERENCE),**details)


def fingerprints(run):
    items={}
    for path in sorted(run.rglob('*')):
        require(not path.is_symlink(),'evidence symlink '+str(path))
        if path.is_file() and path != run/'seal.json':
            items[str(path.relative_to(run))]=digest(path)
    return items


def check_seal(run):
    require(run.is_dir() and run.resolve()==run,'invalid run path')
    files=read(run/'seal.json')
    require(files and files==fingerprints(run),'missing or changed sealed file')


def audit(run):
    import verify
    require(__debug__, 'audits require assertions enabled')
    check_seal(run)
    protocol=read(run/'protocol.json')
    require(protocol['stage'] in ('p0','p1') and protocol['trials']==TRIALS and
            protocol['lock']==digest(LOCK) and protocol['threads']==THREADS,'protocol drift')
    hashes=dict(line.split('  ',1)[::-1] for line in LOCK.read_text().splitlines())
    require(lock_inputs(ROOT,hashes)==read(run/'frozen.json'),'inputs changed')
    require(read(run/'mapping_inputs.json')['audit']==audit_outbound(HERE),'outbound drift')
    stored=read(run/'results.json')
    recomputed=score(run,True)
    verify.same(stored,recomputed,'comparison')
    print('audit PASS',protocol['stage'],'performance',stored['performance_met'],flush=True)
    return stored

def seal(run):
    save(run/'seal.json', fingerprints(run))


def paired_prior(base, prior, identity, paired):
    expected=base/'C/mapping/optimized_map.pcd'
    require(prior==expected and identity==paired,'frozen C prior mismatch')
    return expected


PAIRED=('D_base','D_search','D')
LOOPS={
    'off':      (False,False,0.,False),
    'btc':      (True,True,0.,False),
    'nearest':  (True,False,1.,False),
    'original': (True,True,1.,False),
    'extended': (True,True,1.,True)}


def localization_config(folder):
    require(folder.name in PAIRED, 'unknown P1 group')
    cfg=yaml.safe_load(OLD.read_text())
    cfg['localization'].update(map_index_path=str(folder.parent/'outbound.idx'),
        multi_hypothesis_en=folder.name!='D_base',full_scan_quality_en=folder.name=='D')
    return cfg


def check_pair(folder,spec):
    run=folder.parent
    protocol=read(run/'protocol.json')
    base=Path(protocol['base'])
    require(protocol['stage']=='p1' and digest(base/'seal.json')==protocol['base_seal'],
            'P0 provenance')
    cfg=folder/'profile.yaml'
    require(yaml.safe_load(cfg.read_text())==localization_config(folder) and
            spec['index_sha256']==digest(run/'outbound.idx'), 'paired index or profile mismatch')
    return paired_prior(base,Path(spec['prior']),spec['map'],read(base/'C/binding.json')['map']),cfg


def loop_profile(name):
    _,btc,near,multi=LOOPS[name]
    return dict(loop_closure=dict(btc_enabled=btc,proximity_radius_m=near,multi_source_en=multi))


def p1(run,base):
    errors=[]
    try:
        # No truth, full-course bag, or return query is available through this manifest.
        manifest=base/'C/manifest.json'
        mapping_dir=base/'C/mapping'
        verify_offline(mapping_dir,read(manifest))
        command(run/'index.log',[str(LIB/'sa_livo/build_map_index'),str(manifest),str(mapping_dir),
                                 str(run/'outbound.idx')])
        index=digest(run/'outbound.idx')
        for group in PAIRED:
            folder=new_run(run/group)
            profile=folder/'profile.yaml'
            profile.write_text(yaml.safe_dump(localization_config(folder)))
            errors.extend(localize(folder,mapping_dir/'optimized_map.pcd',profile,index_sha256=index))
            require(digest(run/'outbound.idx')==index,'index mutated during tracking')
    except Exception as exc:
        errors.append('D '+repr(exc))
    for name,(enabled,*_) in LOOPS.items():
        try:
            folder=new_run(run/'L'/name)
            (folder/'sensor.yaml').write_text(yaml.safe_dump(sensor_for('A')))
            profile=folder/'profile.yaml'
            profile.write_text(yaml.safe_dump(loop_profile(name)))
            launch(folder,HERE/'input/livo.bag','hawkins_full',enabled,profile)
        except Exception as exc:
            errors.append('L/'+name+' '+repr(exc))
    check_seal(base)
    return errors


def loop_target_met(scores):
    # A true hit can coexist with an unverified edge at the very same query.
    return (scores['verdict']=='PASS' and scores['recall'] is not None
            and scores['recall']>=.8 and scores['wrong_edges']==0
            and not scores['unknown_edges'] and not scores['V'] and not scores['U'])


def check_loop_support(rows,edges):
    expected={(e['a'],e['b']) for e in edges}
    actual={(int(r['target']),int(r['source'])) for r in rows}
    require(len(rows)==len(edges)==len(expected) and actual==expected,
            'loop support does not match graph')
    for row in rows:
        require(int(row['scan_count'])>0 and int(row['support_blocks'])>0 and
                all(np.isfinite(float(row[k])) and float(row[k])>0.
                    for k in ('cap','raw_trace','weighted_trace')), 'unattributed loop support')


def score_loops(run,truth,auditing):
    import score_loop as loops
    import verify
    from score_runs import associated,aligned
    result={}
    signature=None
    for name in LOOPS:
        group=run/'L'/name
        params=read(group/'params.json')
        profile=loop_profile(name)
        require(yaml.safe_load((group/'sensor.yaml').read_text())==sensor_for('A') and
                yaml.safe_load((group/'profile.yaml').read_text())==profile and
                params['/laserMapping/common/direct_bag_path']==str(HERE/'input/livo.bag') and
                params['/laserMapping/loop_closure/enabled']==LOOPS[name][0] and
                all(params['/laserMapping/loop_closure/'+k]==v for k,v in profile['loop_closure'].items()),
                'L controls '+name)
        mapping_dir=group/'mapping'
        raw=mapping_dir/'raw_trajectory.tum'
        control=(digest(raw),verify.streams(group/'mapping.log'))
        require(signature in (None,control),'L frontend or input mismatch '+name)
        signature=control
        if name=='off':
            result[name]=dict(raw=aligned(*associated(raw,truth)),raw_sha256=signature[0])
            continue
        out=group/'loop_score'
        with tempfile.TemporaryDirectory() as temp:
            dest=Path(temp) if auditing else new_run(out)
            metric=loops.run(mapping_dir,dest,loops.REFERENCE)
            if auditing:
                for f in ('queries.json','edges.json','labels.json','candidates.csv'):
                    require(digest(dest/f)==digest(out/f),'changed loop evidence '+name+'/'+f)
        require(metric['status']=='SCORED','incomplete graph '+name)
        if name=='extended':
            evidence=loops.table(mapping_dir/'loop_information.csv')
            check_loop_support(evidence,read(out/'edges.json'))
            metric['support_groups']=len(evidence)
        m=metric['return_vs_outbound']
        metric['target_met']=loop_target_met(m)
        result[name]=metric
    return result


def score_p1(run,truth,auditing):
    from score_runs import Outbound
    base=Path(read(run/'protocol.json')['base'])
    check_seal(base)
    frozen=read(base/'results.json')
    require(frozen['stage']=='p0','wrong base stage')
    prior=Outbound(base/'C/mapping/optimized_trajectory.tum',truth)
    require(np.allclose(prior.transform,frozen['maps']['C']['fit']['T_reference_map'],atol=1e-10,rtol=0),
            'C alignment changed')
    location={}
    for name in PAIRED:
        item=trial_scores(run/name,truth,prior,auditing)
        location[name]=item
        require(item['map']==frozen['localization']['C']['map'] and
                item['parameters']==location['D_base']['parameters'],'D comparison mismatch')
    loop=score_loops(run,truth,auditing)
    return dict(localization=location,loops=loop,index_sha256=digest(run/'outbound.idx'),
                performance_met=location['D']['passed']==4 and loop['extended']['target_met'])


def protocol(stage, base):
    # Include untracked C++ changes as this workspace may have no commit for a build.
    source=ROOT/'src/sa_livo'
    files = [source/'CMakeLists.txt']
    for directory in ('cmake','include','src','tools','tests','launch','config'):
        files.extend(p for p in (source/directory).rglob('*') if p.is_file() and
                     p.suffix in ('.cmake','.h','.hpp','.cpp','.launch','.yaml','.py'))
    return dict(stage=stage,host=platform.node(),threads=THREADS,lock=digest(LOCK),trials=TRIALS,
                concurrent_masters=dict(timing=3,localization=4,mapping=1),
                base=str(base) if base else None,base_seal=digest(base/'seal.json') if base else None,
                program=version(),head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                source={str(p.relative_to(ROOT)):digest(p) for p in sorted(files)},
                scope='Only Hawkins Long Corridor. No cross-environment validation.',
                turn_ns=TURN,thresholds=dict(m=.5,deg=5,start_s=30,continuous_s=5,max_gap_s=.5),
                python=sys.version)


def execute(stage, run, base):
    os.environ.update(THREADS)
    sys.path.insert(0,str(ROOT/'scripts'))
    start=protocol(stage, base)
    save(run/'protocol.json',start)
    manifest=freeze(run)
    if stage=='p0':
        failures=p0(run,manifest)
    else:
        failures=p1(run,base)
    if failures:
        save(run/'errors.json',failures)
        raise RuntimeError(str(failures))
    require(version()==start['program'],'build or scripts changed during run')
    results=score(run,False)
    save(run/'results.json',results)
    seal(run)
    print('sealed',run,'performance',results['performance_met'])
    return int(not results['performance_met'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    for name in ('freeze','p0','p1','audit'):
        opt=sub.add_parser(name)
        opt.add_argument('--run' if name=='audit' else '--out',required=True,type=Path)
        if name=='freeze':
            opt.add_argument('--mapping-only',action='store_true')
        if name=='p1':
            opt.add_argument('--base',required=True,type=Path)
    args=parser.parse_args()
    run=None
    try:
        if args.action=='audit':
            audit(args.run.absolute())
            return 0
        base=None
        if args.action=='p1':
            base=args.base.absolute()
            require(audit(base)['stage']=='p0','missing P0')
            require(base not in args.out.resolve().parents, 'P1 must be separate')
        run=new_run(args.out)
        if args.action=='freeze':
            print(freeze(run,args.mapping_only)['audit'])
            return 0
        return execute(args.action,run,base)
    except Exception as exc:
        import traceback
        failure=traceback.format_exc()
        print(failure,file=sys.stderr)
        if run and not (run/'seal.json').exists():
            save(run/'failure.json',dict(reason=repr(exc),trace=failure,
                 not_recorded=[f'{g}/{t}' for g in (MAPS if args.action=='p0' else PAIRED)
                               for t in TRIALS if not (run/g/'localization'/t/'capture.json').is_file()]))
        return 2


if __name__ == '__main__':
    sys.exit(main())
