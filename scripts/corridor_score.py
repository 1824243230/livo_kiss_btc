"""Offline verification for strengthen-corridor-lio. Never imported by the capture worker."""
import csv
import json
from pathlib import Path
import numpy as np
import yaml

import hawkins_recovery as h
from hawkins_recovery import ROOT, TOPICS, ODOM, require, sha, dump, read_table
import hawkins_corridor_lio as cli


def read(path):
    return json.loads(path.read_text())


def registration(root, out, group):
    ref = root/('P0' if group=='P0' else 'new')
    h.validate_seal(out,{'observer.jsonl','delivery.csv','params.yaml','config.yaml','manifest.json',
                         'pose_validity.jsonl','handshake.json','observations.csv','launch.log',
                         'runtime.json','libraries.json','subscriptions.json'})
    require(sha(ref/'manifest.json')==(ref/'manifest.sha256').read_text(),'freeze changed')
    frozen = read(ref/'manifest.json')
    meta = read(out/'manifest.json')
    require(group==meta['group'] and all(meta[k]==v for k,v in frozen.items()),'manifest mismatch')
    require(meta['inputs']['bag']==cli.BAG_SHA and meta['inputs']['mask']==cli.MASK_SHA,'dataset mismatch')
    require(meta['clock']==h.CLOCK,'unregistered schedule')
    libs = {str(Path(p).resolve()):meta['inputs'][k] for k,p in meta['paths'].items() if '.so' in Path(p).name}
    require(read(out/'libraries.json')==libs,'runtime library mismatch')
    require('Landlock enforced' in (out/'launch.log').read_text(errors='replace'),'missing isolation')
    topics = read(out/'subscriptions.json')
    require(sorted(x[0] for x in topics if x[1].startswith('sensor_msgs/'))==sorted(TOPICS),
            'sensor subscriptions changed')
    params = yaml.safe_load((out/'params.yaml').read_text())
    def take(k):
        return params.pop('/laserMapping/'+k)
    require(take('evaluation/output_dir')==str(out) and take('evaluation/pose_validity_session')==
            take('evo/seq_name')==meta['session'], 'session mismatch')
    for key,value in cli.parameters(group).items():
        require(take('saif/corridor_lio/'+key)==value,'wrong mode or zero-visual flag')
    require(not any('/corridor_lio/' in k for k in params) and
            params.get('/laserMapping/common/direct_bag_path')=='' and
            params.get('/laserMapping/evaluation/record_observations') is True,'unexpected parameters')
    rt = read(out/'runtime.json')
    require(rt.pop('pid')>0 and rt['omp']=='4' and rt['blas']=='1','thread count changed')
    return params,rt


def reference():
    import evaluate_hawkins as evaluator
    require(sha(evaluator.REFERENCE)=='e4b6d79ac500d517dbb88c8933df31ca6b0bffb2fdf5e5988456be81f7280b64',
            'wrong reference')
    return evaluator.load(evaluator.REFERENCE,True)


def trial(out,ref,baseline):
    # Reuse the established first-publication and independent Horn score checks.
    # All new groups have their own ledger, never the old auxiliary-vision one.
    group=out.name.split('-')[0]
    stages=h.STAGES
    try:
        h.STAGES={group:None}
        result,data=h.trial(out,ref,baseline)
    finally:
        h.STAGES=stages
    require(result['poses']==2756 and result['matched']==1366,'incomplete sample')
    logs=read_table(out/'observations.csv')
    result.update(predicted=sum(int(r['solved'])==0 for r in logs))
    observed=[json.loads(line) for line in (out/'observer.jsonl').read_text().splitlines()]
    result.update(inspect_events(out,logs,[x for x in observed if x['topic']==ODOM]))
    return result,data,[(r['header_ns'],r['point_hash'],r['imu_hash']) for r in logs]


def verify(root,group):
    order=cli.groups(group)
    metadata = None
    files = []
    for g in order:
        for n in (1,2):
            out=root/'runs'/f'{g}-{n}'
            actual=registration(root,out,g)
            if metadata is None:
                metadata=actual
            require(actual==metadata,'uncontrolled parameter or machine change')
            files.append((g,n,out))
    # Verify seals/identities before reading the external reference.
    ref=reference()
    rows,controls,parity={},{},{}
    baseline=identities=None
    for g,n,out in files:
        result,data,ids=trial(out,ref,baseline)
        if baseline is None:
            baseline,identities=data,ids
        require(ids==identities,'input cut changed')
        if g in ('P0','B','S'):
            controls[g,n]=data
            parity[out.name]=h.parity(controls.get(('B' if g=='S' else 'P0',n),baseline),data)
        rows[out.name]=result
        print(out.name,json.dumps(result,sort_keys=True),flush=True)
    if group=='all': report(root,rows,parity)
    require(all(parity.values()),'off/observer equivalence failed')
    return dict(rows=rows,equivalence=parity)


def dispatch(root,action,group):
    if action in ('matrix','prefix'): return run_matrix(root,action=='prefix')
    if action=='audit-fields': return audit_fields(root)
    if action=='verify':
        result=verify(root,group)
        print('equivalence',result['equivalence'])
        return result
    raise ValueError('unsupported action')


def axis_error(a,b):
    norm=np.linalg.norm(a)*np.linalg.norm(b)
    require(np.isfinite(norm) and norm>0,'invalid axis')
    return float(np.degrees(np.arccos(np.clip(abs(np.dot(a,b))/norm,0.,1.))))


def verdict(rows,holdout=None,parity=False,prefix=False):
    require(set(rows)=={f'{g}-{n}' for n in (1,2) for g in cli.MODES},'incomplete matrix')
    keys=('ate_rmse_m','ax_95','ax_150')
    paired=lambda a,b,fields,strict: all(
        (rows[f'{a}-{i}'][k]<rows[f'{b}-{i}'][k] if strict else
         rows[f'{a}-{i}'][k]<=rows[f'{b}-{i}'][k]) for i in (1,2) for k in fields)
    laser=paired('Z','Z0',keys,True)
    target=cli.passed([rows['F-1'],rows['F-2']])
    stable=paired('F','B',keys+('rpe1_rmse_m','rpe20_rmse_m'),False)
    evidence={}
    for label,ref in [('structure','I'),('intensity','K')]:
        evidence[label]=bool(holdout and paired('F',ref,keys,True) and
            all(rows[f'F-{i}'].get(label,0)>0 and holdout.get(f'F-{i}',{}).get(label,{}).get('consistent',False)
                for i in (1,2)))
    return dict(target=target,laser_independent=laser,no_regression=stable,attribution=evidence,
                default_eligible=bool(target and stable and laser and parity and prefix and
                                      all(evidence.values()) and all(rows[f'F-{i}']['admitted']>=
                                      rows[f'B-{i}']['admitted'] for i in (1,2))))


def cloud(msg):
    expected=[('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('ring',16,4),('time',18,7)]
    require(not msg.is_bigendian and msg.point_step==22 and msg.row_step==22*msg.width
            and [(f.name,f.offset,f.datatype) for f in msg.fields]==expected and
            all(f.count==1 for f in msg.fields),'unexpected PointCloud2 format')
    return np.frombuffer(msg.data,dtype=[('p','<f4',3),('intensity','<f4'),('ring','<u2'),('time','<f4')])


def audit_fields(root):
    import rosbag
    path=cli.DATA/'livo.bag'
    require(sha(path)==cli.BAG_SHA,'unknown bag')
    hist=np.zeros((16,256),dtype=np.int64)
    with rosbag.Bag(str(path)) as bag,(root/'fields.csv').open('x') as out:
        writer=csv.writer(out)
        writer.writerow(['scan_ns','ring','n','missing','zero','saturated','p05','median','p95'])
        for i,(_,m,t) in enumerate(bag.read_messages(topics=[TOPICS[2]]),1):
            pts=cloud(m)
            ring=pts['ring'].astype(int)
            values=pts['intensity']
            require(np.max(ring)<16 and np.all(np.isfinite(values)) and np.all(values==np.rint(values))
                    and np.all((values>=0)&(values<=255)),'unsupported reflectance')
            bins=np.bincount(ring*256+values.astype(int),minlength=4096).reshape(16,256)
            hist+=bins
            for r,histogram in enumerate(bins):
                total=int(histogram.sum())
                q=np.searchsorted(histogram.cumsum(),[.05*total,.50*total,.95*total])
                writer.writerow([t.to_nsec(),r,total,int(not total),histogram[0],histogram[-1],*q])
    all_rings=hist.sum(axis=0)
    require(i==2777 and int(hist.sum())==79648766,'wrong field count')
    result=dict(scans=i,returns=int(hist.sum()),zero=int(all_rings[0]),saturated=int(all_rings[-1]),
                median=int(np.searchsorted(all_rings.cumsum(),hist.sum()/2)),
                rings=hist.sum(axis=1).tolist(),sha=sha(root/'fields.csv'))
    dump(root/'fields.json',result)
    print(result)


PREFIX={'F':('original','future','dark','gap'),'Z0':('original','pixels'),'Z':('original','pixels')}


def run_matrix(root,prefix):
    jobs=[(g,1,v) for g,variants in PREFIX.items() for v in variants] if prefix else [
        (g,n,None) for g in cli.MODES if g!='P0' for n in (1,2)]
    if not prefix:
        for n in (1,2):
            registration(root,root/'runs'/f'P0-{n}','P0')
        prefix_evidence(root)
    for g,n,v in jobs:
        out=root/('prefix' if v else 'runs')/(g+'-'+(v or str(n)))
        if not out.exists():
            cli.run_one(root,g,n,v)
        registration(root,out,g)
        print('Sealed',out.name,flush=True)
    if prefix:
        evidence=prefix_evidence(root)
        print(evidence)
        path=root/'prefix'/'checks.json'
        if path.exists():
            require(read(path)==evidence,'inconsistent reproduction')
        else:
            dump(path,evidence)


def prefix_evidence(root):
    reports={}
    trials=[]
    for g,variants in PREFIX.items():
        original=None
        for variant in variants:
            out=root/'prefix'/f'{g}-{variant}'
            trials.append(registration(root,out,g))
            require(trials[0]==trials[-1],'prefix environment changed')
            h.validate_seal(out,{'input_digest.csv','corridor_events.csv','corridor_sources.csv'})
            events=read_table(out/'corridor_events.csv')
            logs=read_table(out/'observations.csv')
            sent=read_table(out/'input_digest.csv')
            trace=[json.loads(s) for s in (out/'pose_validity.jsonl').read_text().splitlines()]
            obs=[json.loads(s) for s in (out/'observer.jsonl').read_text().splitlines()]
            require(len(events)>=50 and [x['event'] for x in events]==[x['header_ns'] for x in logs],
                    'prefix event mismatch '+out.name)
            require(trace[-1]['kind']=='end' and trace[-1]['dropped']==0,'incomplete trace')
            # During a camera gap, the node may commit independent scan-only
            # states without a corresponding camera event or visual ledger row.
            count=sum(x['kind']=='state' for x in trace)
            require(count==len(events) or (variant=='gap' and count>len(events)),
                    'commit/event mismatch')
            h.bind_states(trace,count)
            for row in obs:
                h.verify_payload(row)
            for topic in (ODOM,'/tf'):
                h.check_stream([x for x in trace if x.get('topic')==topic],
                               [x for x in obs if x['topic']==topic],count)
            start=int(sent[0]['ns'])
            n=sum(max(int(e['event']),int(e['imu_ns']))<=start+11900000000 for e in events)
            require(n>=50,'insufficient completed prefix')
            if g.startswith('Z'):
                require(all(all(float(e[k])==0. for k in ('visual','q','rhs','blocks'))
                            for e in events),'pixel information leaked into zero control')
            require(len(sent)==len(read_table(out/'delivery.csv')),'input proof incomplete')
            keys={ (row['topic'],int(row['ns'])):row['digest'] for row in sent }
            outputs=[(x['source_ns'],x['digest']) for x in obs if x['topic']==ODOM]
            selected=[{k:v for k,v in e.items() if k not in ('start_ns','commit_ns')} for e in events]
            sources=read_table(out/'corridor_sources.csv')
            if variant=='original':
                original=keys,outputs,selected,sources
                continue
            first,states,ledger,raw=original
            if variant=='gap':
                missing=set(first)-set(keys)
                require(missing and not set(keys)-set(first) and all(t==TOPICS[0] and
                        5e9<=s-start<8e9 for t,s in missing) and
                        all(first[k]==v for k,v in keys.items()),'wrong gap injection')
                require(any(int(e['event'])>=start+8e9 for e in events) and
                        not any(5e9<=int(e['event'])-start<8e9 for e in events),'missing camera recovery')
                reports['scan_only']=count-len(events)
                reports['missing_images']=len(missing)
                continue
            require(keys.keys()==first.keys(),'different schedule')
            changed=[k for k in keys if keys[k]!=first[k]]
            require({k[0] for k in changed}==(set(TOPICS) if variant=='future' else {TOPICS[0]}),
                    'wrong perturbation')
            if variant=='dark':
                black=[e for e in events if 7e9<=int(e['event'])-start<10e9]
                require(black and all(float(e['visual'])==float(e['rhs'])==0 for e in black),'black image leak')
                reports['black_events']=len(black)
                continue
            if variant=='future':
                require(all(s>start+12e9 for _,s in changed),'modified prefix')
            else:
                n=len(events)
                require(len(states)==n,'pixel replacement changed clock')
            require(outputs[:n]==states[:n] and selected[:n]==ledger[:n],'prefix mismatch '+out.name)
            cut=int(events[n-1]['event'])
            require([e for e in sources if int(e['event'])<=cut]==[e for e in raw if int(e['event'])<=cut],
                    'changed laser identities')
            reports[out.name]=n
    return reports


def inspect_events(out,logs,observed):
    from collections import Counter,defaultdict
    group=out.name.split('-')[0]
    measured=dict(reasons=dict(Counter(r['reason'] for r in logs)))
    need=np.asarray([int(r['header_ns']) for r in logs])
    require(len(need)>0 and (np.diff(need)>0).all() and max(np.diff(need))<=200000000,
            'event spacing')
    sent=read_table(out/'delivery.csv')
    offset=int(sent[0]['plan_ns'])-int(sent[0]['header_ns'])
    ready=need+offset
    for topic in TOPICS[1:]:
        data=np.array([[int(r['coverage_ns']),int(r['header_ns'])] for r in sent if r['topic']==topic])
        j=np.searchsorted(np.maximum.accumulate(data[:,0]),need)
        ready=np.maximum(ready,data[j,1]+offset)
    lag=np.array([x['received'] for x in observed])-ready
    measured['over_100_ms']=int(sum(lag>100000000))
    measured['max_gap_ms']=float(max(np.diff(need))*1.e-6)
    if not cli.MODES[group]:
        return measured
    h.validate_seal(out,{'corridor_events.csv','corridor_sources.csv'})
    events=read_table(out/'corridor_events.csv')
    require(len(events)==len(logs),'incomplete event ledger')
    imu=np.array([int(r['header_ns']) for r in sent if r['topic']==TOPICS[1]])
    require(np.array_equal(imu[np.searchsorted(imu,need)],
                           np.array([int(e['imu_ns']) for e in events])),'incorrect IMU cut')
    seen=set()
    totals=defaultdict(float)
    pair=defaultdict(set)
    metadata={}
    with (out/'corridor_sources.csv').open() as stream:
        for row in csv.DictReader(stream):
            scan,i=int(row['scan_ns']),int(row['index'])
            require(i%3==1 and (scan,i) not in seen and 0<=int(row['ring'])<16,'reused laser samples')
            seen.add((scan,i))
            event,ref=int(row['event']),int(row['reference'])
            source,kind=int(row['source']),int(row['kind'])
            role=row['role']
            require(ref<event and role in ('current','history') and kind in (1,2) and
                    scan<=int(row['stamp_ns'])<(event if role=='current' else ref),'unknown or future measurement')
            key=(event,source)
            meta=(ref,kind,float(row['gain']),float(row['variance']),float(row['shift']))
            require(metadata.setdefault(key,meta)==meta and meta[2]>0 and meta[3]>0 and np.isfinite(meta[4]),
                    'inconsistent contribution')
            pair[key].add(role)
    for key,roles in pair.items():
        require(len(roles)==2,'missing side')
        ref,kind,gain,_,_=metadata[key]
        totals[key[0],kind]+=gain
    counts=Counter(k[0] for k in pair)
    for e,row,obs in zip(events,logs,observed):
        stamp=int(e['event'])
        require(int(e['version'])==int(obs['stream_seq']),'state revision mismatch')
        require(stamp==int(row['header_ns']) and e['blocked']!=row['admitted'] and
                e['solved']==row['solved'] and int(e['start_ns'])<=int(e['commit_ns'])<=obs['received']
                and e['mode']==cli.MODES[group] and int(e['zero_visual'])==int(group.startswith('Z')),
                'event identity or timing')
        require(int(e['attempt_s'])<=64 and int(e['attempt_i'])<=64 and int(e['refs'])<=5 and
                counts[stamp]==int(e['selected'])<=24,'wrong event budget')
        for k,label in enumerate(('gain_s','gain_i'),1):
            require(np.isclose(totals[stamp,k],float(e[label]),atol=1e-14,rtol=1e-8),'wrong gain')
        if group.startswith('Z'):
            require(all(float(e[k])==0. for k in ('visual','rhs','q','blocks')),'visual leakage')
        if group in ('C','H','Z0'):
            require(not any(int(e[k]) for k in ('echoes','factors','selected')),'unexpected auxiliary laser')
    measured.update(independent_samples=len(seen),laser_events=len(counts),
                    known=sum(int(e['known']) for e in events),
                    weak_single=sum(int(e['weak'])==1 for e in events),
                    confirmed=sum(int(e['confirmed']) for e in events),
                    projected=sum(int(e['projected']) for e in events),
                    with_vision=sum(float(e['visual'])>0. for e in events),
                    sum_abs_delta_m=sum(abs(float(e['delta'])) for e in events))
    for k,label in enumerate(('structure','intensity'),1):
        measured[label]=sum(m[1]==k for m in metadata.values())
        measured[label+'_gain_m2']=sum(m[2] for m in metadata.values() if m[1]==k)
    require((not measured['structure'] or group in ('K','F','S','Z')) and
            (not measured['intensity'] or group in ('I','F','S','Z')),'incorrect group')
    return measured


def report(root,rows,equivalence):
    from corridor_holdout import compare_run
    evidence=prefix_evidence(root)
    binding=read(root/'holdout.json')
    require(binding['table']==sha(root/'holdout.csv') and binding['raw']==sha(root/'held_points.bin')
            and binding['bag']==cli.BAG_SHA,'changed holdout')
    held={}
    for g in ('S','C','H','K','I','F','Z'):
        for i in (1,2):
            run=f'{g}-{i}'
            held[run]=compare_run(root,root/'runs'/run)
    result=verdict(rows,held,all(equivalence.values()),bool(evidence))
    manifest={name:sha(Path(__file__).with_name(name)) for name in
              ('evaluate_hawkins.py','hawkins_recovery.py','hawkins_corridor_lio.py',
               'corridor_holdout.py','corridor_score.py')}
    manifest.update(reference=sha(ROOT/'dataset/Long_Corridor_Rosbag/ground_truth_path.csv'),
                    protocol=sha(root/'protocol.md'),fields=sha(root/'fields.csv'),
                    old=sha(root/'P0/manifest.json'),new=sha(root/'new/manifest.json'))
    data=dict(rows=rows,holdout=held,verdict=result,parity=equivalence,prefix=evidence,manifest=manifest)
    path=root/'score'
    if path.exists():
        h.validate_seal(path,{'metrics.csv','results.json'})
        require(read(path/'results.json')==data,'independent rerun differs')
    else:
        path.mkdir()
        dump(path/'results.json',data)
        fields=['trial']+sorted(set().union(*(row.keys() for row in rows.values())))
        with (path/'metrics.csv').open('x') as f:
            out=csv.DictWriter(f,fields)
            out.writeheader()
            for name,row in rows.items():
                out.writerow(dict(row,trial=name))
        dump(path/'sealed.json',{name:sha(path/name) for name in ['metrics.csv','results.json']})
    print('verdict',result)
