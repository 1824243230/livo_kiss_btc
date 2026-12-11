"""Evidence checks for the generic loop and fixed-map replay runner."""
from bisect import bisect_left
from collections import Counter, defaultdict
import csv
from pathlib import Path
import numpy as np
from ncd_common import fit_rigid, errors, pose


def verdict(status, reason, **metrics):
    return dict(status=status, reason=reason, **metrics)


def finite_pose(values):
    try:
        a = np.asarray(values, dtype=float)
        return a.shape == (7,) and np.all(np.isfinite(a)) and abs(np.linalg.norm(a[3:]) - 1) < 1e-3
    except (TypeError, ValueError):
        return False


def epochs(events):
    """Prefer the producer's epoch and detect legacy rollbacks in status time."""
    epoch, previous = 0, None
    explicit_progress = any(e.get('time_source') == 'processed_sensor' and 'epoch' in e for e in events)
    for event in events:
        t = event.get('source_stamp', 0.)
        if 'epoch' in event:
            epoch = event['epoch']
        elif not explicit_progress and event['kind'] == 'status' and previous is not None and 0 < t < previous:
            epoch += 1
        if event['kind'] == 'status' and t > 0:
            previous = t
        yield epoch, event


def pose_leaks(events):
    statuses, poses = defaultdict(list), []
    for epoch, event in epochs(events):
        if event['kind'] == 'status':
            statuses[epoch].append((event['source_stamp'], event.get('valid', False)))
        elif event['kind'] == 'pose':
            poses.append((epoch, event))
    leaks = []
    for epoch, event in poses:
        candidates = [s for s in statuses[epoch] if s[0] <= event['source_stamp']]
        if not finite_pose(event.get('pose')) or not candidates or not max(candidates, key=lambda s:s[0])[1]:
            leaks.append(event)
    return leaks


def pose_validity_metrics(events, ledger):
    observed = [e for e in events if e['kind'] == 'pose']
    if any(not finite_pose(e.get('pose')) for e in observed):
        return verdict('FAIL', 'non-finite or malformed published pose', invalid_poses=[
            e for e in observed if not finite_pose(e.get('pose'))])
    if not ledger or ledger[0].get('kind') != 'begin' or ledger[-1].get('kind') != 'end':
        return verdict('BLOCKED', 'missing complete producer ledger')
    session = ledger[0].get('session')
    if (not session or ledger[0].get('version') != 2 or ledger[-1].get('dropped', 0)
            or any(r.get('session') != session for r in ledger)):
        return verdict('BLOCKED', 'incomplete or inconsistent producer session')
    fields = ('session','epoch','state_seq','generation','base_ns','valid','continuous','pending')
    seq = pubs = 0
    state = None
    stream = Counter()
    published = {}
    for r in ledger[1:-1]:
        if any(key not in r for key in fields):
            return verdict('BLOCKED','incomplete publication context')
        if r['kind'] == 'state':
            seq += 1
            if r['state_seq'] != seq:
                return verdict('BLOCKED','missing producer state transition')
            state = r
            continue
        if r['kind'] != 'publish' or not state or r['state_seq'] != seq:
            return verdict('BLOCKED','publication references an unavailable state')
        if not r['valid'] or r['pending'] or not r['continuous'] or r['generation'] != state['generation']:
            return verdict('FAIL','invalid producer state at publication')
        if any(state[k] != r[k] for k in fields):
            return verdict('BLOCKED','publication context mismatch')
        topic = r.get('topic')
        pubs += 1
        stream[topic] += 1
        if r.get('publication_id') != pubs or r.get('stream_seq') != stream[topic]:
            return verdict('BLOCKED','publication sequence gap')
        t = r.get('source_ns')
        if r.get('output') == 'prediction':
            if not all(k in r for k in ('support_start_ns','support_end_ns','support_samples')):
                return verdict('BLOCKED','missing prediction support')
            if not (r['base_ns'] == r['support_start_ns'] <= t <= r['support_end_ns'] and r['support_samples'] > 0):
                return verdict('FAIL','prediction outside sensor support')
        elif r.get('output') != 'estimate' or t != r['base_ns']:
            return verdict('FAIL','estimate timestamp differs from committed state')
        key = (session, topic, t, r.get('digest'))
        if key in published:
            return verdict('BLOCKED','ambiguous publication identity')
        published[key] = r
    keys = [(e.get('session'), e.get('topic'), e.get('source_ns'), e.get('digest')) for e in observed]
    if ledger[-1].get('publications') != pubs or Counter(keys) != Counter(published.keys()):
        return verdict('BLOCKED','subscriber and producer publication counts or identities differ')
    return verdict('PASS','all observed poses have valid producer evidence', publications=pubs)


def coverage_result(observed, baseline):
    if baseline is None or not np.isfinite(baseline) or baseline <= 0:
        return verdict('BLOCKED','no usable coverage baseline')
    return verdict('PASS' if observed + 1e-12 >= .95 * baseline else 'FAIL',
                   'valid sensor-time coverage', valid_time_coverage=observed, baseline=baseline)


def state_metrics(events, begin, end, intervals=None):
    intervals = {0:(begin,end)} if intervals is None else intervals
    series = defaultdict(list)
    for ep,e in epochs(events):
        if e['kind'] == 'status' and 'source_stamp' in e:
            series[ep].append((e['source_stamp'],e['valid']))
    valid = duration = 0.
    for ep,(lo,hi) in intervals.items():
        duration += max(0.,hi-lo)
        states = sorted(series[ep],key=lambda x:x[0])
        for (t,ok),(after,_) in zip(states,states[1:]+[(hi,False)]):
            if ok:
                valid += max(0., min(hi,after) - max(lo,t))
    return dict(valid_time_coverage=valid/duration if duration else 0., valid_seconds=valid)


class Reference:
    """Truth samples with a bounded timestamp association, in a single sensor epoch."""
    def __init__(self, rows):
        self.rows = sorted(rows, key=lambda r:r[0])
        self.stamps = [r[0] for r in self.rows]
        if any(not np.isfinite(r[0]) or not finite_pose(r[1:]) for r in self.rows):
            raise ValueError('invalid reference sample')
        if any(a >= b for a,b in zip(self.stamps,self.stamps[1:])):
            raise ValueError('duplicate reference time')

    def at(self, stamp, tolerance=.05):
        i = bisect_left(self.stamps,stamp)
        candidates = self.rows[max(0,i-1):i+1]
        if candidates:
            row = min(candidates,key=lambda r:abs(r[0]-stamp))
            if abs(row[0]-stamp) <= tolerance + 1e-9:
                return pose(row[1:4],row[4:])
        return None


def accuracy_result(estimate, reference, baseline, max_rmse=.2):
    if reference is None or baseline is None:
        return verdict('BLOCKED','missing reference or baseline')
    try:
        truth = Reference(reference)
        def score(rows):
            pairs = [(row,truth.at(row[0])) for row in rows]
            pairs = [(row,p) for row,p in pairs if p is not None]
            if len(pairs)<3 or any(not finite_pose(row[1:]) for row,_ in pairs):
                raise ValueError('insufficient valid associated poses')
            xyz = np.array([row[1:4] for row,_ in pairs])
            target = np.array([p[:3,3] for _,p in pairs])
            t = fit_rigid(xyz,target)
            d = xyz@t[:3,:3].T + t[:3,3] - target
            return float(np.sqrt(np.mean(np.sum(d*d,axis=1)))), len(pairs)
        rms,count = score(estimate)
        base,base_count = score(baseline)
    except (ValueError,np.linalg.LinAlgError) as exc:
        return verdict('FAIL', str(exc))
    ok = rms <= max_rmse and count >= .95*base_count
    return verdict('PASS' if ok else 'FAIL','rigidly aligned translation error and sample coverage',
                   ate_rmse_m=rms, baseline_rmse_m=base, matched=count)


def accuracy_by_epoch(events, references, baselines, max_rmse, intervals):
    results = {}
    for ep in intervals:
        if ep not in references or ep not in baselines:
            return verdict('BLOCKED','missing reference for epoch')
        rows = [[e['source_stamp'], *e['pose']] for epoch,e in epochs(events)
                if epoch==ep and e['kind']=='pose' and e['topic']=='/localization/pose']
        results[ep] = accuracy_result(rows,references[ep],baselines[ep],max_rmse)
    return verdict('PASS' if results and all(r['status']=='PASS' for r in results.values()) else 'FAIL',
                   'per-epoch accuracy', epochs=results)


def mapping_reference(settings, worker):
    binding = settings.get('mapping_reference',{})
    if (binding.get('bag_sha256') != worker.get('mapping_bag_sha256') or
        binding.get('calibration_id') != settings.get('calibration_id') or
        binding.get('reference_frame') != 'imu' or binding.get('time_domain') != 'imu_header'):
        return None
    for k in ('calibration_sha256','sensor_params_sha256','camera_params_sha256'):
        if not worker.get(k) or worker[k] != binding.get(k):
            return None
    intervals = {r['epoch']:(r['start'],r['end']) for r in worker.get('mapping_sensor_intervals',[])}
    segments = {}
    for r in binding.get('segments',[]):
        ep = r['epoch']
        if ep not in intervals or ep in segments or intervals[ep] != (r['start'],r['end']):
            return None
        try:
            rows = np.loadtxt(r['trajectory'], comments='#',ndmin=2).tolist()
            if not rows or any(len(row) != 8 for row in rows):
                return None
            segments[ep] = Reference(rows)
        except (KeyError, OSError, TypeError, ValueError):
            return None
    return dict(intervals=intervals,segments=segments) if segments else None


def graph_integrity(folder, reference):
    mapping = Path(folder)/'mapping'
    wrong = compared = accepted = 0
    invalid = []
    if not (mapping/'graph_edges.csv').is_file() or not (mapping/'submaps.csv').is_file():
        return verdict('BLOCKED','mapping graph was not exported')
    try:
        with (mapping/'submaps.csv').open() as f:
            times = {}
            for row in csv.DictReader(f):
                stamp = int(row['stamp_ns']) / 1e9 if row.get('stamp_ns') else float(row['timestamp'])
                index = int(row['id'])
                if index in times or not np.isfinite(stamp):
                    return verdict('BLOCKED', 'duplicate anchor or invalid timestamp')
                times[index] = stamp
    except (UnicodeError, KeyError, TypeError, ValueError) as exc:
        return verdict('BLOCKED', 'unreadable anchor timestamps: ' + str(exc))
    ref=Reference(reference) if reference is not None and not isinstance(reference,dict) else reference
    with (mapping/'graph_edges.csv').open('rb') as f:
        names=f.readline().decode(errors='replace').strip().split(',')
        if not {'a','b','loop','tx','ty','tz','qx','qy','qz','qw'}.issubset(names):
            return verdict('BLOCKED', 'missing mapping edge columns')
        for line,raw in enumerate(f,2):
            try:
                values=next(csv.reader([raw.decode().strip()]))
                row=dict(zip(names,values))
                if row.get('loop')=='0':
                    continue
                accepted += 1
                if row.get('loop')!='1' or len(values)!=len(names):
                    raise ValueError('invalid edge record')
                a,b=int(row['a']),int(row['b'])
                v=list(map(float,[row[k] for k in ('tx','ty','tz','qx','qy','qz','qw')]))
                if a==b or a not in times or b not in times or not finite_pose(v):
                    raise ValueError('invalid endpoints or relative pose')
                bound=ref
                if isinstance(ref,dict):
                    eps=[ep for ep,(lo,hi) in ref['intervals'].items() if lo<=times[a]<=hi and lo<=times[b]<=hi]
                    if len(eps)>1: continue
                    if not eps: raise ValueError('edge crosses reference epochs')
                    bound=ref['segments'].get(eps[0])
                if bound is None: continue
                p,q=(bound.at(times[i]) for i in (a,b))
                if p is None or q is None: continue
                d,angle=errors(np.linalg.inv(p)@q,pose(v[:3],v[3:]))
                compared+=1
                wrong+=int(d>.2+1e-8 or angle>3.+1e-8)
            except UnicodeDecodeError:
                accepted+=1
                wrong+=1
                invalid.append(dict(line=line,raw=raw.decode(errors='replace').strip(),reason='invalid encoding'))
            except (ValueError,KeyError) as exc:
                wrong+=1
                invalid.append(dict(line=line,raw=raw.decode(errors='replace').strip(),reason=str(exc)))
    if wrong: status='FAIL'
    elif compared<accepted: status='BLOCKED'
    else: status='PASS'
    count=None if status=='BLOCKED' and not compared else wrong
    return verdict(status,'measured graph edges versus independent mapping reference',accepted_edges=accepted,
                   compared_edges=compared,wrong_acceptances=count,invalid_rows=invalid,
                   wrong_per_accepted=count/accepted if count is not None and accepted else None)


def scenario_result(name,labels,events,output,reference=None):
    graph = {}
    if name=='RepeatedStructureReplay' and output is not None:
        graph=graph_integrity(output,reference)
        candidates=Path(output)/'mapping/loops.csv'
        if candidates.is_file():
            with candidates.open() as f:
                graph['evaluated_candidates']=sum(int(r['target'])>=0 for r in csv.DictReader(f))
        if graph['status']=='FAIL': return graph
    if not (labels and labels.get('schema_version')==1 and labels.get('scenario')==name and
            labels.get('provenance') and labels.get('intervals') and
            (name!='RepeatedStructureReplay' or labels.get('reference_frame')=='imu')):
        return verdict('BLOCKED','missing independent scenario labels')
    series=defaultdict(list)
    for ep,e in epochs(events):
        if e['kind']=='status' and e.get('source_stamp',0)>0:
            series[ep].append(e)
    missing=False
    expected=labels.get('expected_tracking_valid')
    if labels.get('expected_recovery')=='reject': expected=False
    if expected is None and name=='HealthyLowLightReplay': expected=True
    if expected is None and name!='ClockResetReplay':
        return verdict('BLOCKED','missing labelled expected tracking outcome')
    for interval in labels['intervals']:
        start,end=interval['start'],interval['end']
        rows=sorted(series[interval.get('epoch',0)],key=lambda e:e['source_stamp'])
        if not rows or rows[0]['source_stamp']>start or rows[-1]['source_stamp']<end: missing=True
        preceding=[e for e in rows if e['source_stamp']<=start]
        relevant=preceding[-1:]+[e for e in rows if start<e['source_stamp']<=end]
        if expected is not None and any(e.get('valid')!=expected for e in relevant):
            return verdict('FAIL','published validity differs from independent label')
    if missing: return verdict('BLOCKED','missing sensor time coverage of labelled interval')
    if name=='ClockResetReplay' and len(series)<2: return verdict('BLOCKED','missing clock reset evidence')
    if name=='RepeatedStructureReplay':
        return graph or verdict('BLOCKED','missing graph evidence')
    return verdict('PASS','labelled sensor intervals checked')
