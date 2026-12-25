#!/usr/bin/python3
"""Versioned, serial Hawkins comparisons. Sensor work never imports the scorer."""
import argparse
import csv
import hashlib
import json
import os
import platform
import struct
import subprocess
import sys
import time
from pathlib import Path
import yaml

import degenerate_contract as dc
from run_comparison import HERE, ROOT, digest, read, save, require
from run_comparison import LIB, ROS, RIG, TRIALS, new_run, seal, check_seal, audit_outbound

sys.path.insert(0,str(ROOT/'scripts'))


def programs():
    targets = [HERE/name for name in ('degenerate_contract.py','run_degenerate.py','score_degenerate.py')]
    targets += [ROOT/'src/yh_livo/launch/localization.launch',dc.old.OLD,dc.LOCK,ROOT/'src/yh_livo/tests/run_ros_test.py']
    targets.extend([HERE/'prepare.py',ROOT/'src/yh_livo/launch/mapping_livo_loop.launch'])
    require(all(f.is_file() for f in targets),'missing required program')
    # Hash the discovered files. Only the two OpenSpec locks keep their
    # original manifest keys when their changes move into dated archives.
    locks = ((dc.old.LOCK,dc.old.CHANGE), (dc.LOCK,dc.CHANGE))
    require(all(path.resolve()==path for path,_ in locks),'aliased input lock')
    versions = dc.old.version()
    versions.update({str(f.relative_to(ROOT)):digest(f) for f in targets})
    for path, change in locks:
        key = str(Path('openspec/changes')/change/path.name)
        versions[key] = versions.pop(str(path.relative_to(ROOT)))
    return versions


def prepare(out, lock):
    os.environ.update(dc.old.THREADS)
    dc.baseline(lock)
    root = dc.fresh(out)
    save(root/'plan.json', dc.plan())
    save(root/'runtime.json', runtime())
    return root


def runtime():
    return dict(host=platform.node(), platform=platform.platform(), python=sys.version,
                threads={k:os.environ[k] for k in dc.old.THREADS}, sha256=programs())


def validated(run):
    require(__debug__ and run.absolute() == run.resolve() and run.is_dir(), 'invalid run')
    root = run.resolve()
    for name in ('plan.json','runtime.json'):
        require((root/name).resolve() == root/name, 'aliased registration')
    dc.validate_plan(read(root/'plan.json'))
    require(read(root/'runtime.json') == runtime(), 'machine or binary drift')
    dc.baseline(dc.LOCK)
    return root


def check(root):
    print('protocol verified',root)
    return 0



BASE, POST = dc.BASE, dc.POST
MANIFEST = BASE/'C/manifest.json'
B_RAW = BASE/'B/mapping/raw_trajectory.tum'
OFFLINE = str(LIB/'yh_livo/offline_mapping')
FROZEN = ('C1f','C2','C3v','C3n')


def invoke(log, args):
    print(time.strftime('%T'),log,flush=True)
    cmd = ['/usr/bin/time','-f','%e %M','-o',str(log.with_suffix('.resources'))]+list(map(str,args))
    with log.open('x') as f:
        code = subprocess.call(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
    save(log.with_suffix('.command.json'),dict(argv=cmd,exit=code))
    return code


def isolated(out, sources=()):
    """Remove both dataset trees, then mount only explicitly permitted inputs."""
    spec = dc.check_source(read(MANIFEST),verify_contents=False)
    args = ['bwrap','--ro-bind','/','/','--dev','/dev','--proc','/proc',
            '--tmpfs',ROOT/'bag','--tmpfs',ROOT/'validation','--tmpfs','/tmp']
    for path in [MANIFEST,*(spec[k] for k in spec['sha256']),*sources]:
        args += ['--ro-bind',path,path]
    return args+['--bind',out,out,'--setenv','ROS_HOME','/tmp']


def bias_digest(stamps, fixed):
    with (B_RAW.parent/'observations.csv').open() as f:
        rows = {int(r['stamp_ns']):[float(r[k]) for k in ('bgx','bgy','bgz','bax','bay','baz')]
                for r in csv.DictReader(f)}
    h = hashlib.sha256()
    for t in stamps:
        h.update(struct.pack('<Q6d',t,*rows[min(rows) if fixed else t]))
    return h.hexdigest()


def check_holdout(folder, doc):
    h = hashlib.sha256()
    selected = set()
    supported = []
    with (folder/'holdout.csv').open() as f:
        for row in csv.DictReader(f):
            key = int(row['scan_header_ns']),int(row['index'])
            require(key not in selected and key[1]%3 and key[0]<dc.old.TURN,'duplicate or training echo')
            selected.add(key)
            h.update(struct.pack('<QQ',*key))
            if int(row['reference_scan_ns'] or 0):
                require(int(row['reference_scan_ns']) != key[0], 'holdout self-match')
                supported.append(float(row['residual_m']))
    metrics = doc['holdout']
    require(len(selected)==metrics['points']==43494 and h.hexdigest()==dc.HOLDOUT==metrics['sha256']
            and len(supported)==metrics['covered'] and metrics['unsupported']==43494-len(supported),
            'holdout identity or coverage')
    rms = (sum(x*x for x in supported)/len(supported))**.5
    require(metrics['passed'] and metrics['training_overlap']==0 and metrics['min_coverage']==.05 and metrics['max_rmse_m']==.5 and
            abs(rms-metrics['rmse_m']) < 1e-6 and rms<=.5 and len(supported)>=.05*43494,
            'holdout consistency')
    return metrics


def solver_failure(group,label):
    log = (group/'solve.log').read_text(errors='replace')
    require('frames=1275 imu=26328 scans=1307 points=16796433' in log and
            'offline_mapping failed:' in log,'offline tool failed to start '+label)
    files = [f for f in group.glob('mapping.failure.*') if f.is_file()]
    require(len(files)==1 and not (group/'mapping').exists(),'unclassified solve failure')
    doc = yaml.safe_load(files[0].read_text())
    require(isinstance(doc,dict) and doc.get('manifest')==str(MANIFEST) and
            doc.get('complete') is False and isinstance(doc.get('error'),str) and
            doc['error'].strip() and log.split('offline_mapping failed: ')[1:]==[doc['error']+'\n'],
            'wrong failure record '+label)
    return doc['error']


def holdout_summary(folder,label,spec,source=None):
    path = folder/'offline_summary.yaml'
    require((folder/'offline_summary.sha256').read_text().strip()==digest(path),'summary changed')
    doc = yaml.safe_load(path.read_text())
    require(doc['complete'] and doc['schema']=='offline-degenerate-v1' and
            doc['variant']==label and doc['input_sha256']==spec['sha256'] and
            doc['stop_ns']==dc.old.TURN and
            (source is None or doc['source_summary_sha256']==digest(source/'offline_summary.yaml'))
            and doc['sha256']['holdout.csv']==digest(folder/'holdout.csv'),'mismatched holdout source')
    return doc


def read_mapping(root, label):
    group = root/'mapping'/label
    folder = group/'mapping'
    spec = read(MANIFEST)
    dc.check_source(spec,verify_contents=False)
    require(digest(folder/'raw_trajectory.tum')==spec['sha256']['trajectory'],'wrong initial B')
    if label=='C0':
        doc = dc.old.verify_offline(folder,spec)
        stats = group/'check'
        doc['holdout'] = holdout_summary(stats,label,spec,folder)['holdout']
    else:
        stats = folder
        doc = holdout_summary(folder,label,spec)
        require(doc['complete'] and doc['input_sha256']==spec['sha256'] and
                doc['calibration_id']==RIG and doc['stop_ns']==dc.old.TURN and
                doc['schema']=='offline-degenerate-v1' and doc['variant']==label and
                doc['profile_sha256']==digest(group/'profile.json') and
                read(group/'profile.json')=={'variant':label}, 'wrong profile '+label)
        for file, sha in doc['sha256'].items():
            require(Path(file).name==file and digest(folder/file)==sha,'damaged map '+file)
        with (folder/'keyframes.csv').open() as f:
            keys = [int(row[0]) for row in list(csv.reader(f))[1:]]
        require(doc['initial_bias_sha256']==bias_digest(keys,label in FROZEN),
                'initial biases changed '+label)
        require(len(doc['iterations'])==(1 if label in FROZEN else 2), 'unexpected reassociation')
    check_holdout(stats,doc)
    return doc


def check_controls(docs):
    reference = None
    for label in FROZEN:
        if label not in docs:
            continue
        doc = docs[label]
        it = doc['iterations'][0]
        signature = [doc['initial_bias_sha256']]+[it[k] for k in
            ('association_sha256','plane_sha256','vision_sha256','plane_observations')]
        require(reference in (None,signature),'unpaired frozen group '+label)
        reference = signature
        require((it['visual_observations']==0)==(label=='C3v') and
                (it['plane_normal_observations']==0)==(label=='C3n'),'unexpected ablation '+label)


def online_check(folder):
    import online_probe
    saved = read(folder/'metrics.json')
    for key,value in saved.pop('sha256').items():
        require(digest(folder/key)==value, 'online probe drift')
    require(online_probe.recompute(folder)==saved,'online replay mismatch')
    with (folder/'mapping/observations.csv').open() as f:
        stamps = [int(r['stamp_ns']) for r in csv.DictReader(f)]
    with (B_RAW.parent/'observations.csv').open() as f:
        expected = [int(r['stamp_ns']) for r in csv.DictReader(f)]
    require(len(expected)==1275 and saved['expected_frames']==1275 and
            read(folder/'request.json')['sensor_sha256']==digest(BASE/'B/sensor.yaml'),
            'wrong B configuration or frame count')
    return dict(timing=saved, identical_stamps=stamps==expected, frames=len(stamps),
                missing=sorted(set(expected)-set(stamps)),extra=sorted(set(stamps)-set(expected)),
                same_trajectory=digest(folder/'mapping/raw_trajectory.tum')==digest(B_RAW))


def mapping_exit(result):
    if result['online_exit']:
        return 2
    online = result['online']
    return int(bool(any(not result['groups'][k]['available'] for k in dc.VARIANTS) or
                    not online['identical_stamps'] or online['timing']['dropped_frames']))


def mapping(root):
    out = new_run(root/'mapping')
    dc.old.freeze(out,mapping_only=True)
    online = out/'online'
    code = invoke(out/'online.log',ROS+[sys.executable,HERE/'online_probe.py',
                  '--sensor',BASE/'B/sensor.yaml','--out',online])
    result = dict(online_exit=code,groups={})
    if code==0:
        result['online'] = online_check(online)
    docs = {}
    for label in dc.VARIANTS:
        group = new_run(out/label)
        settings = []
        if label!='C0':
            save(group/'profile.json',dc.plan()['profiles'][label])
            settings = ['--profile',group/'profile.json']
        cmd = isolated(group)+[OFFLINE,'--manifest',MANIFEST]
        target = group/'mapping'
        rc = invoke(group/'solve.log',cmd+['--output',target]+settings)
        item = result['groups'][label] = dict(solve_exit=rc,available=False)
        if rc:
            require(rc==1, 'solver crashed '+label)
            item['failure'] = solver_failure(group,label)
            continue
        if label=='C0':
            rc = invoke(group/'holdout.log',cmd+['--holdout',target,'--output',group/'check'])
            item['holdout_exit'] = rc
            if rc:
                failures = list(group.glob('check.failure.*/offline_summary.yaml'))
                require(rc==1 and len(failures)==1,'C0 holdout launch failure')
                failed = yaml.safe_load(failures[0].read_text())
                require(failed['complete'] is False and failed['variant']=='C0' and
                        failed['holdout']['passed'] is False and failed['holdout']['sha256']==dc.HOLDOUT
                        and failed['source_summary_sha256']==digest(target/'offline_summary.yaml'),
                        'invalid C0 diagnostic')
                item['failure'] = failed['error']
                continue
        dc.old.command(group/'verify.log',[OFFLINE,'--verify',str(target)])
        docs[label] = read_mapping(root,label)
        item['available'] = True
    check_controls(docs)
    result['exit'] = mapping_exit(result)
    save(out/'collection.json',result)
    seal(out)
    return result['exit']

def launch_args(name,prior,trial,profile):
    return ['roslaunch','yh_livo','localization.launch','map_path:='+str(prior),'calibration_id:='+RIG,
            'sensor_params_file:='+str(trial/'sensor.yaml'),'camera_params_file:='+str(HERE/'camera.yaml'),
            'localization_overrides_file:='+str(profile),'motion_query:='+str(TRIALS[name][2]).lower(),
            'use_sim_time:=true','output_dir:='+str(trial)]


def take(folder,name):
    """Separate process with an empty master. No reference poses or earlier trial results."""
    import ncd_replay
    import evaluate_ncd
    import rosbag
    assets,trial,profile = dc.validate_pair(folder,name,read(folder/'binding.json'))
    start,duration,motion = TRIALS[name]
    bag = HERE/'input'/(name+'.bag')
    stats = read(bag.with_suffix('.json'))
    require(digest(bag)==dc.locks(dc.LOCK)[str(bag.relative_to(ROOT))], 'changed return segment')
    with rosbag.Bag(str(bag)) as data:
        info = dict(bag=str(bag),begin=data.get_start_time(),end=data.get_end_time())
    require(info['begin']>dc.old.TURN/1e9 and info['end']-info['begin']>duration-.1, 'invalid segment')
    new_run(trial)
    sensor = yaml.safe_load((HERE/'sensor.yaml').read_text())
    sensor['evo']['seq_name'] = 'hawkins_'+name
    (trial/'sensor.yaml').write_text(yaml.safe_dump(sensor))
    s = sensor['common']
    channels = dict(lidar=s['lid_topic'],imu=s['imu_topic'],image=s['img_topic'])
    save(trial/'manifest.json',dict(sequences=dict(hawkins=info),profile=channels,thresholds=dict(clock_wait_s=3)))
    save(trial/'request.json',dict(offset=0.,start_s=start,motion_query=motion,map=assets['identity'],
                                  bag_sha256=digest(bag),input_counts=stats['count']))
    cmd = launch_args(name,assets['prior'],trial,profile)
    params = evaluate_ncd.effective(cmd)
    save(trial/'launch.json',cmd)
    save(trial/'params.json',params)

    def on_ready(rospy):
        live = {k:rospy.get_param(k) for k in params}
        save(trial/'actual.json',live)
        dc.validate_parameters(params,live,folder.name,name,assets,trial)

    return ncd_replay.capture(trial,trial,query='hawkins',prior=Path(assets['prior']),
                              launch_command=cmd,on_ready=on_ready)


def prepare_assets(root,label):
    out = new_run(root/'localization'/label/'assets')
    folder = BASE/'C/mapping' if label=='C' else root/'mapping/C5/mapping'
    command = isolated(out,[folder])+[LIB/'yh_livo/build_map_index',MANIFEST,folder,
                                     out/'outbound.idx','--evidence',out/'outbound.rays']
    require(invoke(out/'build.log',command)==0,'failed to build '+label+' index')
    save(out/'binding.json',dc.assets_for(root,label))


def validate_trial(folder,name):
    assets,trial,profile = dc.validate_pair(folder,name,read(folder/'binding.json'))
    req = read(trial/'request.json')
    plan = TRIALS[name]
    bag = HERE/'input'/(name+'.bag')
    require(read(trial/'launch.json')==launch_args(name,assets['prior'],trial,profile) and
            req['offset']==0 and req['start_s']==plan[0] and req['motion_query'] is plan[2] and
            req['map']==assets['identity'] and req['input_counts']==read(bag.with_suffix('.json'))['count']
            and req['bag_sha256']==dc.locks(dc.LOCK)[str(bag.relative_to(ROOT))], 'request '+name)
    params = read(trial/'params.json')
    return dc.validate_parameters(params,read(trial/'actual.json'),folder.name,name,assets,trial)


def localization(root):
    check_seal(root/'mapping')
    out = new_run(root/'localization')
    c5 = read(root/'mapping/collection.json')['groups']['C5']['available']
    rows = dc.assignments(c5)
    seen = set()
    signature = None
    for row in rows:
        if row['unavailable']:
            continue
        label,mode,name = (row[k] for k in ('map','mode','name'))
        if label not in seen:
            prepare_assets(root,label)
            seen.add(label)
        folder = out/label/mode
        if not folder.exists():
            new_run(folder)
            assets = dc.assets_for(root,label)
            settings = folder/'profile.yaml'
            settings.write_text(yaml.safe_dump(dc.profile(mode,assets)))
            save(folder/'binding.json',dict(mode=mode,assets=assets,profile_sha256=digest(settings),starts=TRIALS))
        row['exit'] = invoke(folder/(name+'.log'),ROS+[sys.executable,HERE/'run_degenerate.py',
                                                      'take','--folder',folder,'--name',name])
        if row['exit']==0:
            sig = validate_trial(folder,name)
            require(signature in (None,sig),'unregistered change between trials')
            signature = sig
    code = 2 if any(row.get('exit',0) for row in rows) else int(not c5)
    save(out/'collection.json',dict(rows=rows,parameters=signature,exit=code))
    seal(out)
    return code

def queue_stats(trial):
    with (trial/'sensor_queues.csv').open() as f:
        rows = [{k:int(v) for k,v in row.items()} for row in csv.DictReader(f)]
    require(rows and rows[-1]['processed_ns']>0, 'missing sensor diagnostics')
    fields = [stream+suffix for stream in ('lidar','imu','image') for suffix in ('_peak','_drops')]
    for k in fields:
        values = [row[k] for row in rows]
        require(values==sorted(values) and values[0]>=0,'queue counter reset')
    return {k:rows[-1][k] for k in fields}


def check_collection(root):
    for stage in ('mapping','localization'):
        check_seal(root/stage)
    source = read(root/'mapping/collection.json')
    require(list(source['groups'])==list(dc.VARIANTS), 'missing solve')
    require(read(root/'mapping/mapping_inputs.json')['audit']==audit_outbound(HERE),'outbound audit drift')
    for label,run in source['groups'].items():
        group = root/'mapping'/label
        cmd = read(group/'solve.command.json')
        require(cmd['exit']==run['solve_exit'] and run['available']==(cmd['exit']==0 and not run.get('holdout_exit')) and
                (group/'mapping').exists()==(cmd['exit']==0), 'unverified solve '+label)
        if run['available']:
            require(read(group/'verify.command.json')['exit']==0,'unverified map')
        elif cmd['exit']:
            require(cmd['exit']==1 and solver_failure(group,label)==run.get('failure'),
                    'unverified solve failure '+label)
    batch = read(root/'localization/collection.json')
    rows = batch['rows']
    planned = dc.assignments(source['groups']['C5']['available'])
    require([{k:v for k,v in row.items() if k!='exit'} for row in rows]==planned,
            'trial denominator or order changed')
    for row in rows:
        group = root/'localization'/row['map']/row['mode']
        name = row['name']
        if row['unavailable']:
            require(not (group/'localization'/name).exists(),'substituted map')
        else:
            require(read(group/(name+'.command.json'))['exit']==row['exit'],'changed trial status')
    return source,batch


def performance(guards,loc):
    official = loc['C5']['L6']
    require(type(official['passed']) is int and 0<=official['passed']<=4 and
            official['wrong_count']>=0 and official['overflows']>=0, 'invalid trial totals')
    verdict = guards.get('C5',{})
    return bool(verdict.get('improved') and verdict.get('stage_target') and
                official['passed']==4 and not official['wrong_count'] and not official['overflows']
                and official['trials']['motion_239']['fixed_tail']['passed'])


def summarize_batch(root, auditing=False):
    import numpy as np
    import verify
    import score_degenerate as scorer
    source,batch = check_collection(root)
    truth = scorer.Reference(scorer.REFERENCE)
    gyro = scorer.read_gyro(HERE/'input/outbound.bag')
    expected = list(map(int,scorer.c.read_tum(B_RAW).times))
    require(len(expected)==1275,'wrong source frame count')
    scores,guards,docs = {},{},{}
    require(read(root/'mapping/online.command.json')['exit']==source['online_exit'] and
            source['exit']==mapping_exit(source),'mapping outcome changed')
    online = {} if source['online_exit'] else online_check(root/'mapping/online')
    verify.same(online,source.get('online',{}),'online timestamps')
    for name,path in [('B',B_RAW),('C',BASE/'C/mapping/optimized_trajectory.tum')]+[
            (label,root/'mapping'/label/'mapping/optimized_trajectory.tum')
            for label,r in source['groups'].items() if r['available']]:
        if name in dc.VARIANTS:
            docs[name] = read_mapping(root,name)
        scores[name] = scorer.score_mapping(path,truth,expected,gyro)
        if name!='B':
            guards[name] = scorer.guarded_comparison(scores['B'],scores[name],expected)
    check_controls(docs)
    loc = {'C':{},'C5':{}}
    priors = {}
    assets = {}
    incomplete = [['B','online','missing or invalid timing evidence']] if source['online_exit'] else []
    for row in batch['rows']:
        label,mode,name = row['map'],row['mode'],row['name']
        section = loc[label].setdefault(mode,dict(denominator=4,passed=0,wrong_count=0,overflows=0,trials={}))
        if row['unavailable']:
            section['trials'][name] = dict(unavailable=row['unavailable'])
            continue
        group = root/'localization'/label/mode
        trial = group/'localization'/name
        if label not in assets:
            assets[label] = dc.assets_for(root,label)
            require(assets[label]==read(group.parent/'assets/binding.json'),'asset binding changed')
            priors[label] = scorer.Outbound(Path(assets[label]['trajectory']),truth)
        prior = priors[label]
        if row['exit']:
            incomplete.append([label,mode,name,'capture'])
            if not (trial/'events.jsonl').is_file() or not (trial/'capture.json').is_file():
                section['trials'][name] = dict(unavailable='capture failure')
                continue
        require(validate_trial(group,name)==batch['parameters'],'unpaired actual settings')
        queues = queue_stats(trial)
        overflow = sum(n for k,n in queues.items() if k.endswith('_drops'))
        record = scorer.score_trial(trial,truth,prior,assets[label]['identity'],input_overflow=overflow)
        record['queues'] = queues
        record['candidates'] = scorer.candidate_summary(trial,truth,prior)
        section['trials'][name] = record
        if record['evidence_complete'] and not row['exit']:
            # Read both the recorded ROS bag and independent event log, including
            # generation launch stamps and every published pose.
            inverse = (np.linalg.inv(prior.transform),prior.poses,prior.reference)
            verify.check_trial(group,name,TRIALS[name],record,truth,dc.old.TOPICS,inverse,HERE)
            section['passed'] += int(record['metrics']['verdict']=='PASS')
        else:
            incomplete.append([label,mode,name,'unverified evidence'])
        section['wrong_count'] += record['wrong_count']
        section['overflows'] += record['input_overflow']
    require(all(len(v['trials'])==4 for modes in loc.values() for v in modes.values()), 'denominator drift')
    outcome = performance(guards,loc) and not incomplete
    return dict(scope='Only Hawkins Long Corridor. Reference body assumed coincident with IMU.',
                reference_sha256=digest(scorer.REFERENCE), maps=scores,comparison=guards,
                online=online, mapping=docs,assets=assets,localization=loc,
                incomplete=incomplete,performance_met=outcome,
                exit=2 if incomplete else int(not outcome or source['exit'] or batch['exit']))


def score(root):
    results = summarize_batch(root)
    out = new_run(root/'scoring')
    save(out/'results.json',results)
    seal(out)
    seal(root)
    print('global target',results['performance_met'],'exit',results['exit'],flush=True)
    return results['exit']


def audit(root):
    import verify
    check_seal(root)
    check_seal(root/'scoring')
    stored = read(root/'scoring/results.json')
    recomputed = summarize_batch(root,True)
    verify.same(stored,recomputed,'full recomputation')
    require(not recomputed['incomplete'],'incomplete evidence')
    print('audit PASS, recorded score exit',stored['exit'],flush=True)
    return 0


STAGES = {'check':check,'mapping':mapping,'localization':localization,'score':score,'audit':audit}


def main():
    os.environ.update(dc.old.THREADS)
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action',required=True)
    opt = sub.add_parser('plan')
    opt.add_argument('--lock', type=Path, required=True)
    opt.add_argument('--out', type=Path, required=True)
    take_cmd = sub.add_parser('take')
    take_cmd.add_argument('--folder',type=Path,required=True)
    take_cmd.add_argument('--name',choices=TRIALS,required=True)
    for stage in STAGES:
        sub.add_parser(stage).add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    if args.action == 'plan':
        print(prepare(args.out,args.lock))
        return 0
    if args.action == 'take':
        return take(args.folder,args.name)
    root = validated(args.run)
    return STAGES[args.action](root)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as exc:
        import traceback
        traceback.print_exc()
        print('invalid protocol or evidence:',repr(exc),file=sys.stderr)
        sys.exit(2)
