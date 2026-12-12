"""Read-only boundary checks on the completed batch, independent of ROS and score modules."""
import csv
import hashlib
import json
import sys
from decimal import Decimal
from pathlib import Path

import yaml

VARIANTS = ['C0','C1','C1f','C2','C3v','C3n','C4','C5']
MODES = {'C':['L'+str(i) for i in range(7)],'C5':['L0','L6']}
STARTS = {'static_0':189.80595,'motion_155':155,'motion_205':205,'motion_239':239}

def read(path):
    return json.loads(path.read_text())

def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()

def stamps(path):
    return [int(Decimal(line.split()[0])*10**9) for line in path.read_text().splitlines()
            if line.strip() and not line.startswith('#')]

def check_failure(root, folder, item):
    error = item['failure']
    assert isinstance(error,str) and error.strip()
    assert not (folder/'verify.command.json').exists()
    if item['solve_exit']==1:
        assert not (folder/'mapping').exists() and 'holdout_exit' not in item
        records = [p for p in folder.glob('mapping.failure.*') if p.is_file()]
        assert len(records)==1
        record = yaml.safe_load(records[0].read_text())
        assert record['manifest']==str(root.parent/'hawkins_p0_20261212_1446/C/manifest.json')
        assert record['complete'] is False and record['error']==error
        log = (folder/'solve.log').read_text()
        assert 'frames=1275 imu=26328 scans=1307 points=16796433' in log
        assert log.split('offline_mapping failed: ')[1:]==[error+'\n']
    else:
        # C0 performs a separate holdout check after the legacy solve succeeded.
        assert folder.name=='C0' and item['solve_exit']==0 and item['holdout_exit']==1
        assert not (folder/'check').exists()
        failures = list(folder.glob('check.failure.*/offline_summary.yaml'))
        assert len(failures)==1
        record = yaml.safe_load(failures[0].read_text())
        assert record['complete'] is False and record['variant']=='C0' and record['error']==error
        assert record['source_summary_sha256']==sha(folder/'mapping/offline_summary.yaml')
        assert record['holdout']['passed'] is False
        assert record['holdout']['sha256']==read(root/'plan.json')['holdout_sha256']

def check_collections(root, data):
    """Reconcile all planned slots, including algorithm failures, before reporting."""
    if not __debug__:
        raise RuntimeError('Boundary checks require Python assertions')
    plan = read(root/'plan.json')
    source = root/'mapping'
    manifest = read(source/'collection.json')
    groups = manifest['groups']
    assert list(groups)==VARIANTS==plan['variants'] and manifest['online_exit']==0
    assert manifest['online']==data['online'] and not data['online']['timing']['dropped_frames']
    available = {k for k,v in groups.items() if v['available']}
    assert manifest['exit']==int(len(available)!=len(VARIANTS))
    assert set(data['mapping'])==available and set(data['maps'])==available|{'B','C'}
    assert set(data['comparison'])==available|{'C'}
    for label,item in groups.items():
        folder = source/label
        assert read(folder/'solve.command.json')['exit']==item['solve_exit']
        if label=='C0' and item['solve_exit']==0:
            assert read(folder/'holdout.command.json')['exit']==item['holdout_exit']
        else:
            assert 'holdout_exit' not in item
        if item['available'] is False:
            check_failure(root,folder,item)
        else:
            assert item['available'] is True and item['solve_exit']==item.get('holdout_exit',0)==0
            assert 'failure' not in item and read(folder/'verify.command.json')['exit']==0

    loc = root/'localization'
    matrix = read(loc/'collection.json')
    expected = []
    missing = 'C5' not in available
    assert matrix['exit']==int(missing)
    assert set(data['assets'])==({'C'} if missing else set(MODES))
    assert set(data['localization'])==set(MODES)
    for label,modes in MODES.items():
        reason = 'C5_not_frozen' if label=='C5' and missing else None
        assert set(data['localization'][label])==set(modes)
        if reason:
            assert not (loc/label).exists()
        for mode in modes:
            section = data['localization'][label][mode]
            assert section['denominator']==4 and set(section['trials'])==set(STARTS)
            for name in STARTS:
                row = dict(map=label,mode=mode,name=name,unavailable=reason)
                trial = section['trials'][name]
                if reason:
                    assert trial==dict(unavailable=reason)
                    assert section['passed']==section['wrong_count']==section['overflows']==0
                else:
                    assert 'unavailable' not in trial
                    row['exit'] = read(loc/label/mode/(name+'.command.json'))['exit']
                    assert row['exit']==0
                expected.append(row)
    assert len(expected)==36 and matrix['rows']==expected
    assert [[r['map'],r['mode'],r['name']] for r in expected]==plan['trials']
    return manifest,matrix

def check_map(root, data, manifest):
    source = root/'mapping'
    expected = source/'online/mapping/raw_trajectory.tum'
    ns = stamps(expected)
    assert len(set(ns))==len(ns)==1275
    assert data['online']['same_trajectory'] and data['online']['identical_stamps']
    assert max(ns) < 1517157350904154062
    print('B -> offline', len(ns), sha(expected))
    ids = None
    for v,item in manifest['groups'].items():
        if not item['available']:
            print(v,'verified failure, solve exit',item['solve_exit'],'holdout exit',item.get('holdout_exit'),
                  item['failure'].strip().splitlines()[-1])
            continue
        folder = source/v
        group = folder/'mapping'
        assert sha(group/'raw_trajectory.tum')==sha(expected)
        assert stamps(group/'optimized_trajectory.tum')==ns
        echoes = set()
        supported = 0
        with ((folder/'check' if v=='C0' else group)/'holdout.csv').open() as f:
            for stamp, index, ref, residual in list(csv.reader(f))[1:]:
                assert int(index)%3 and int(stamp)<1517157350904154062
                echoes.add((stamp,index))
                if ref:
                    assert stamp!=ref and int(ref)<1517157350904154062
                    supported += 1
        assert len(echoes)==43494 and (ids is None or echoes==ids)
        ids = echoes
        evidence = data['mapping'][v]['holdout']
        assert evidence['covered']==supported and evidence['training_overlap']==0
        assert data['comparison'][v]['complete']
        print(v,'timestamps, solve, reload, holdout',supported,len(ids))
    print('offline -> freeze PASS, available',len(data['mapping']),'of',len(VARIANTS))

def check_trial(path, result):
    capture = read(path/'capture.json')
    assert capture['complete'] and capture['sim_time'] and result['evidence_complete']
    assert abs(capture['last_progress']-capture['last_input_lidar'])<=.15
    with (path/'sensor_queues.csv').open() as f:
        counters = list(csv.DictReader(f))[-1]
    count = sum(int(v) for k,v in counters.items() if k.endswith('_drops'))
    assert all(result['queues'][k]==int(counters[k]) for k in result['queues'])
    assert result['input_overflow']>=count
    events = [json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]
    published = sorted(e['ns'] for e in events if e['kind']=='pose')
    states = [e for e in events if e['kind']=='progress']
    valid = [e['ns'] for e in states if e['state']=='TRACKING' and e['valid']]
    assert published==valid==[e['ns'] for e in result['pose_errors']]
    wrong = [e for e in result['pose_errors'] if e['translation_m']>.5 or e['rotation_deg']>5.]
    assert result['wrong_count']==len(wrong)
    assert result['first_wrong']==(wrong[0] if wrong else None)
    assert not wrong or result['metrics']['verdict']=='FAIL'
    tail = result['fixed_tail']
    end = tail['end_ns']
    start = end-5000000000
    if path.name=='motion_239':
        assert end==1517157219794140100+279000000000
    correct = set(published)-{e['ns'] for e in wrong}
    duration = 0
    for i, e in enumerate(states):
        if e['ns'] in correct and e['state']=='TRACKING' and e['valid']:
            right = states[i+1]['ns'] if i+1<len(states) else end
            if i+1==len(states) and end-e['ns']>500000000:
                continue
            duration += max(0, min(right,end,e['ns']+500000000)-max(start,e['ns']))
    assert abs(tail['valid_fraction']-duration/5000000000)<1e-12
    assert not tail['passed'] or (duration==5000000000 and not count and states[-1]['ns'] in correct)
    schedule = result['candidates']['schedule']
    assert schedule['running_peak']<=1 and schedule['pending_peak']<=1
    return len(published), len(wrong), count

def check_location(root,data,manifest,matrix):
    loc = root/'localization'
    prefix = '/laserMapping/localization/'
    names = ['multi_hypothesis_en','full_scan_quality_en','async_verify_en','direction_check_en','cross_view_en']
    flags = ['00000','01000','10000','11000','11100','11110','11111']
    seen = {}
    total = 0
    for label,modes in MODES.items():
        if label not in data['assets']:
            print(label,'not frozen, unrun slots',len(modes)*len(STARTS))
            continue
        binding = read(loc/label/'assets/binding.json')
        for k,digest in binding['sha256'].items():
            assert sha(Path(binding[k]))==digest
        assert binding==data['assets'][label]
        assert ('hawkins_p0_20261212_1446/C/' if label=='C' else str(root/'mapping/C5')) in binding['prior']
        print('freeze -> localization',label,binding['identity']['version'])
        for mode in modes:
            i = int(mode[1])
            group = data['localization'][label][mode]
            passed = poses = bad = drops = 0
            for start,offset in STARTS.items():
                path = loc/label/mode/'localization'/start
                req = read(path/'request.json')
                assert req['offset']==0 and req['start_s']==offset and req['map']==binding['identity']
                pair = (req['bag_sha256'],req['input_counts'])
                assert seen.setdefault(start,pair)==pair
                p = read(path/'actual.json')
                assert p==read(path/'params.json')
                assert p[prefix+'map_path']==binding['prior'] and p[prefix+'map_index_path']==binding['index']
                assert p[prefix+'evidence_path']==(binding['evidence'] if i>=5 else '')
                assert ''.join(str(int(p[prefix+k])) for k in names)==flags[i]
                assert p['/laserMapping/loop_closure/enabled'] is False
                result = group['trials'][start]
                a,b,c = check_trial(path,result)
                total+=1
                passed+=int(result['metrics']['verdict']=='PASS')
                poses+=a
                bad+=b
                drops+=c
            assert (group['denominator'],group['passed'],group['wrong_count'])==(4,passed,bad)
            assert group['overflows']==sum(t['input_overflow'] for t in group['trials'].values())
            print(label,mode,'pass',passed,'poses',poses,'wrong',bad,'queue evictions',drops)
    assert total==sum(r['unavailable'] is None for r in matrix['rows'])
    print('cold starts -> published events -> scoring PASS',total,'of',len(matrix['rows']))
    assert not data['incomplete']
    trial = data['localization']['C5']['L6']
    m = data['comparison'].get('C5')
    ok = bool(m and m['improved'] and m['stage_target'] and trial['passed']==4 and
              not trial['wrong_count'] and not trial['overflows'] and trial['trials']['motion_239']['fixed_tail']['passed'])
    assert ok==data['performance_met'] and data['exit']==int(not ok or manifest['exit'] or matrix['exit'])
    print('interface checks PASS, actual performance_met',ok,'score exit', data['exit'])

if __name__=='__main__':
    root = Path(sys.argv[1]).resolve()
    data = read(root/'scoring/results.json')
    manifest,matrix = check_collections(root,data)
    check_map(root,data,manifest)
    check_location(root,data,manifest,matrix)
