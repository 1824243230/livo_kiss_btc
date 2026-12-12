"""Independent Hawkins scoring. Reference poses enter only after evidence is sealed."""
import csv
import json

import numpy as np
from scipy.spatial.transform import Rotation

from score_runs import Outbound, Reference, REFERENCE, c, map_details, stats
from score_runs import incomplete, read, score_loc, tracking_windows


def read_gyro(bag):
    """One immutable time series for every bias model, in IMU frame rad/s."""
    import rosbag
    stamps, values = [], []
    with rosbag.Bag(str(bag)) as source:
        for _, msg, _ in source.read_messages(topics=['/imu/data']):
            v = msg.angular_velocity
            stamps.append(msg.header.stamp.to_nsec())
            values.append((v.x, v.y, v.z))
    return _series(stamps, values)


def _series(stamps, values):
    stamps, values = np.asarray(stamps, dtype=np.int64), np.asarray(values, dtype=float)
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0) or not np.isfinite(values).all():
        raise ValueError('missing, nonmonotone or nonfinite gyro/bias data')
    return stamps, values


def _biases(path):
    stamps, values = [], []
    with path.open() as source:
        for row in csv.DictReader(source):
            stamps.append(int(row['stamp_ns']))
            values.append([float(row[k]) for k in ('bgx','bgy','bgz','bax','bay','baz')])
    return _series(stamps, values)


def _yaw(rotation):
    """Signed ZYX first angle, undefined at gimbal lock."""
    x, y = rotation[:2, 0]
    return None if np.hypot(x, y) < 1e-12 else float(np.degrees(np.arctan2(y, x)))


def _section(section, prior, gyro, bias):
    lo, hi = section['first_ns'], section['last_ns']
    i, j = np.searchsorted(prior.stamps, [lo, hi])
    ref = np.linalg.inv(prior.reference[i]) @ prior.reference[j]
    est = np.linalg.inv(prior.poses[i]) @ prior.poses[j]
    along = orthogonal = None
    if section['reference_m'] > 0:
        axis = ref[:3, 3] / section['reference_m']
        error = est[:3, 3] - ref[:3, 3]
        along = float(error @ axis)
        orthogonal = float(np.linalg.norm(error - along*axis))
    section.update(along_m=along, orthogonal_m=orthogonal,
                   yaw_error_deg=_yaw(est[:3, :3] @ ref[:3, :3].T))

    # Clip the raw sampling intervals exactly to the common section. Subtract
    # the integer origin before interpolating to preserve sub-microsecond times.
    stamps, rates = gyro
    knots, biases = bias
    if lo < max(stamps[0], knots[0]) or hi > min(stamps[-1], knots[-1]):
        raise ValueError('missing gyro/bias coverage for section')
    times = np.r_[lo, stamps[(lo < stamps) & (stamps < hi)], hi] - lo
    dt = np.diff(times)
    if np.any(dt > 30_000_000):
        raise ValueError('gyro gap in section')
    mid = times[:-1] + .5*dt
    omega = np.column_stack([np.interp(mid, stamps-lo, col) for col in rates.T])
    offsets = np.column_stack([np.interp(mid, knots-lo, col) for col in biases.T])
    increments = Rotation.from_rotvec((omega-offsets[:, :3]) * (dt[:, None]/c.NS))
    integrated = np.eye(3)
    for rotation in increments.as_matrix():
        integrated = integrated @ rotation
    section.update(gyro_yaw_error_deg=_yaw(integrated @ ref[:3, :3].T),
                   gyro_yaw_deg=_yaw(integrated), reference_yaw_deg=_yaw(ref[:3, :3]),
                   gyro_intervals=len(dt))
    for key, block in (('bg_rad_s', slice(0, 3)), ('ba_m_s2', slice(3, 6))):
        values = biases[:, block]
        ends = np.array([np.interp([0, hi-lo], knots-lo, col) for col in values.T])
        section[key] = dict(start=ends[:, 0].tolist(), end=ends[:, 1].tolist(),
                            mean=np.average(offsets[:, block], axis=0, weights=dt).tolist())


def score_mapping(trajectory_path, truth, expected, gyro):
    """Preserve the original rigid fit and 5/30 s nearest-stamp pairing."""
    prior = Outbound(trajectory_path, truth)
    result = map_details(prior, truth, expected)
    raw = trajectory_path.with_name('raw_trajectory.tum')
    result['raw_sha256'] = c.sha(raw)
    bias_file = 'observations.csv' if raw == trajectory_path else 'keyframes.csv'
    bias = _biases(trajectory_path.with_name(bias_file))
    for section in result['sections_s'].values():
        if section is not None:
            _section(section, prior, gyro, bias)
    return result


def guarded_comparison(baseline, candidate, expected):
    """Positive gain means improvement. P95 of relative errors is diagnostic only."""
    def measures(data):
        fit, rpe = data['fit'], data['rpe_s']['30']
        end_m, end_deg = fit['endpoint_relative_error_m_deg']
        return dict(rmse_m=fit['translation_m']['rmse'], p95_m=fit['translation_m']['p95'],
                    p95_deg=fit['rotation_deg']['p95'], endpoint_m=end_m, endpoint_deg=end_deg,
                    rpe30_rmse_m=rpe['translation_m']['rmse'],
                    rpe30_rmse_deg=rpe['rotation_deg']['rmse'])

    same = baseline['times'] == candidate['times'] == list(expected)
    complete = same and baseline['raw_sha256'] == candidate['raw_sha256']
    before, after = measures(baseline), measures(candidate)
    gain = {key: before[key] - after[key] for key in before}
    improved = (complete and gain['rmse_m'] > 0 and gain['p95_m'] > 0 and
                all(delta >= 0 for delta in gain.values()))
    return dict(complete=complete, gain=gain, improved=improved,
                stage_target=complete and after['rmse_m'] < 1.,
                research_target=complete and after['rmse_m'] <= .2 and
                after['p95_m'] <= .30 and after['p95_deg'] <= 2.)


def _coverage(progress, keys, begin, end, extend_last):
    """Hold a sample to the next event or 0.5 s, clipped to [begin, end)."""
    cursor = begin
    covered = largest = 0
    for i, event in enumerate(progress):
        ns = event['ns']
        if not event['valid'] or event['state'] != 'TRACKING' or (event['epoch'], ns) not in keys:
            continue
        if i+1 < len(progress):
            until = progress[i+1]['ns']
        elif extend_last and end-ns <= c.NS//2:
            until = end
        else:
            continue
        lo, hi = max(ns, begin), min(end, ns+c.NS//2, until)
        if hi > lo:
            covered += hi-lo
            largest = max(largest, lo-cursor)
            cursor = hi
    return covered, max(largest, end-cursor)


def fixed_tail(progress, correct, end, complete, overflow):
    """Only exact (epoch, ns) pairs with an in-tolerance global pose extend the tail."""
    start = end-5*c.NS
    covered, gap = _coverage(progress, correct, start, end, complete)
    last = progress[-1]
    last_ok = (complete and 0 < end-last['ns'] <= c.NS//2 and last['valid'] and
               last['state'] == 'TRACKING' and (last['epoch'], last['ns']) in correct)
    degraded = sum(start <= p['ns'] < end and p['state'] == 'DEGRADED' and
                   (not i or progress[i-1]['state'] != 'DEGRADED')
                   for i, p in enumerate(progress))
    return dict(start_ns=start, end_ns=end, valid_fraction=covered/(5*c.NS),
                longest_gap_s=gap/c.NS, degradations=degraded, last_correct=last_ok,
                cold_start_failed=not any(p['state']=='TRACKING' for p in progress),
                passed=complete and covered == 5*c.NS and last_ok and not degraded and not overflow)


def _check_queries(path, progress, queries):
    launches = {}
    for p in progress:
        if p['state'] == 'RELOCALIZING':
            launches.setdefault(p['attempt'], p['ns'])
    if ([q['id'] for q in queries] != list(launches) or
            {int(f.stem) for f in (path/'queries').glob('*.pcd')} != set(launches)):
        raise ValueError('query launch records mismatch')
    for attempt, stamp in launches.items():
        meta = read(path/'queries'/f'{attempt}.yaml')
        if not (abs(meta['launch_stamp']-stamp/c.NS) < 1e-6 and
                meta['anchor_stamp'] <= meta['launch_stamp']):
            raise ValueError('query launch timestamp mismatch')


def score_trial(path, truth, prior, prior_id, *, input_overflow=0):
    """Retain both legacy scores and the processed tail. Audit the fixed 40 s separately."""
    trial = score_loc(path, truth, prior, prior_id)
    records = [json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]
    progress = [r for r in records if r['kind'] == 'progress']
    _check_queries(path, progress, trial['queries'])
    begin = int(truth.times[0]) + round(trial['start_s']*c.NS)
    end = begin + 40*c.NS
    origin = progress[0]['ns']
    clock = None
    lags = []
    for row in records:
        if row['kind'] == 'clock':
            clock = row['value']
        elif row['kind'] == 'progress' and clock is not None:
            lags.append(clock-row['ns']/c.NS)
    lag = stats(lags)
    if lag:
        lag.update(first=lags[0], last=lags[-1], change=lags[-1]-lags[0])
    reasons = trial['status_reasons']
    overrun = sum(n for reason, n in reasons.items()
                  if 'queue overrun' in reason or 'queue overflow' in reason)
    overflow = max(input_overflow, overrun)
    timing = {reason:n for reason, n in reasons.items()
              if any(s in reason.lower() for s in ('timing', 'clock', 'timeout', 'delayed', 'overrun'))}

    # In these external replays poses have no epoch field. score_loc requires
    # a single epoch zero. Never infer a different epoch for an unmatched pose.
    status = {(r['ns'], r['attempt']) for r in records
              if r['kind'] == 'status' and r['valid'] and r['state'] == 'TRACKING'}
    valid = [p for p in progress if p['valid'] and p['state'] == 'TRACKING']
    observed = {(p['epoch'], p['ns']) for p in valid if (p['ns'], p['attempt']) in status}
    poses = sorted((r for r in records if r['kind']=='pose'), key=lambda r: r['ns'])
    correct, errors, wrong = set(), [], []
    for row in poses:
        stamp = row['ns']
        reference = truth.at(stamp)
        if reference is None:
            continue
        d, a = c.errors(reference, prior.transform @ c.pose(row['xyz'], row['quat']))
        error = dict(ns=stamp, epoch=0, seconds=(stamp-origin)/c.NS, translation_m=d, rotation_deg=a)
        errors.append(error)
        if d > .5 or a > 5.:
            wrong.append(error)
        elif (0, stamp) in observed:
            correct.add((0, stamp))

    lidar = [r['ns'] for r in records if r['kind']=='lidar']
    skew = progress[-1]['ns']-lidar[-1] if lidar else None
    capture = trial['capture']
    complete = (capture['complete'] and trial['counts_match'] and not trial['clock_error'] and
                skew is not None and abs(skew) <= 150_000_000 and 0 < end-lidar[-1] <= c.NS//2 and
                begin <= origin <= progress[-1]['ns'] < end and
                abs(capture['last_progress']-progress[-1]['ns']/c.NS) < 1e-6 and
                status == {(p['ns'], p['attempt']) for p in valid} and
                len(observed) == len(valid) == len(poses) == len(errors) and
                observed == {(0, r['ns']) for r in poses} and not trial['metrics']['unscorable'])
    metrics = trial['metrics']
    if wrong and len(wrong) != len(metrics['false_fixes']):
        metrics.update(verdict='FAIL', reason='published valid pose outside tolerance', false_fixes=wrong)
    if not complete:
        for result in (metrics, trial['local_metrics']):
            incomplete(result, 'incomplete input, state, timing or pose evidence')

    # Preserve a later correct interval as a diagnostic even after one wrong fix.
    scored = [dict(p, valid=p['valid'] and (p['epoch'], p['ns']) in correct) for p in progress]
    windows = tracking_windows(scored, [(t, ep, None) for ep, t in correct])
    stable = next((w for w in windows if w['duration_s'] >= 5.), None)
    published = observed & {(0, r['ns']) for r in poses}
    covered, _ = _coverage(progress, published, begin, end, complete)
    trial.update(evidence_complete=complete, first_wrong=wrong[0] if wrong else None,
                 wrong_count=len(wrong), pose_errors=errors, first_stable=stable,
                 longest_correct_s=max((w['duration_s'] for w in windows), default=0.),
                 unpublished_s=(end-begin-covered)/c.NS, input_overflow=overflow, timing_failures=timing,
                 progress_lag_s=lag, last_progress_skew_s=skew/c.NS if skew is not None else None,
                 fixed_tail=fixed_tail(progress, correct, end, complete, overflow))
    return trial


def _candidate_attempt(rows, truth, prior, lidar_imu, directional):
    """Score only the available prefix. Search poses refer to the first query scan."""
    from collections import Counter
    launch = rows[0]
    anchor = c.ns(launch['anchor_stamp'])
    entry = dict(attempt=launch['attempt'], session=launch['session'], epoch=launch['epoch'],
                 anchor_ns=anchor, launch_ns=c.ns(launch['stamp']), reason=rows[-1]['reason'])
    search = next((r for r in rows if r['event']=='search'), None)
    if search is None:
        return dict(entry, classification='cancelled' if rows[-1]['event']=='cancel' else 'incomplete')

    reference = truth.at(anchor)
    def measure(values, target=reference):
        if values is None or target is None:
            return None
        # The published pose and the reference are IMU poses. Apply the
        # calibrated lever arm before using the already-frozen outbound fit.
        estimate = prior.transform @ c.pose(values[:3], values[3:]) @ lidar_imu
        distance, angle = c.errors(target, estimate)
        yaw, expected = _yaw(estimate[:3, :3]), _yaw(target[:3, :3])
        heading = None if yaw is None or expected is None else (yaw-expected+180.) % 360. - 180.
        return dict(translation_m=distance, rotation_deg=angle, heading_error_deg=heading,
                    correct=distance <= .5 and angle <= 5.)

    def correct(error):
        return error is not None and error['correct']

    stages, jobs, proposals = search['stages'], search['jobs'], search['proposals']
    entry.update(complete=search['complete'], gravity=search['gravity'], search_reason=search['reason'],
                 jobs=len(jobs), tiles=len({j['tile'] for j in jobs}),
                 levels=dict(Counter(level for j in jobs for level in j['levels'])),
                 residuals=dict(Counter(j['residual'] for j in jobs)),
                 stages=dict(Counter(s['name'] for s in stages)),
                 elapsed_s=max((s['elapsed'] for s in stages), default=None),
                 proposals=len(proposals), opposite_seeds=sum(p['opposite'] for p in proposals),
                 proposal_reasons=dict(Counter(p['reason'] for p in proposals)),
                 correct_seeds=0, correct_refined=0, correct_sources=[],
                 candidates=[measure(p) for p in search['candidates']], comparisons=[], finals=[])
    for index, p in enumerate(proposals):
        # Both forward and reverse gravity proposals use the global job -1.
        # The opposite flag records direction, independently of origin.
        gravity = (p['job'] == -1 and type(p['opposite']) is bool and p['level'] >= 0 and
                   search['gravity'] not in ('gravity unavailable', 'gravity proposals disabled'))
        tiled = 0 <= p['job'] < len(jobs) and 0 <= p['level'] < len(jobs[p['job']]['levels'])
        if not (gravity or tiled):
            raise ValueError('proposal outside recorded search plan')
        seed = measure(p['seed'])
        # A failed numerical solve can carry a default identity instead of a fit.
        fitted = p['accepted'] or p['reason']=='gravity mismatch' or 'geometric' in p['reason']
        fit = measure(p['pose']) if fitted else None
        entry['correct_seeds'] += correct(seed)
        entry['correct_refined'] += correct(fit)
        if correct(seed) or correct(fit):
            entry['correct_sources'].append(dict(index=index, job=p['job'], level=p['level'],
                opposite=p['opposite'], seed=seed, refined=fit, accepted=p['accepted'], reason=p['reason']))

    for row in rows:
        kind = row['event']
        if kind == 'compare':
            hypotheses = [dict(error=measure(h['pose']), **{k:h[k] for k in (
                'support','conflict','unknown','opposite_support','opposite_conflict',
                'visual','views','scans','bands')}) for h in row['hypotheses']]
            for key in ('winner','winner_without_far'):
                if type(row[key]) is not int or not -1 <= row[key] < len(hypotheses):
                    raise ValueError('invalid comparison winner')
            entry['comparisons'].append(dict(stamp_ns=c.ns(row['stamp']), scan_id=row['scan_id'],
                source_count=len(row.get('sources', ())), seconds=row.get('seconds'),
                visual_sources=row['visual_sources'], hypotheses=hypotheses, winner=row['winner'],
                winner_without_far=row['winner_without_far'], reason=row['reason']))
        elif kind == 'decision':
            entry['decision'] = measure(row['pose'])
        elif kind in ('final','recovery'):
            stamp = c.ns(row['stamp'])
            result = measure(row['pose'], truth.at(stamp))
            if kind == 'recovery':
                entry['recovery'] = result
            else:
                entry['finals'].append(dict(stamp_ns=stamp, scan_id=row['scan_id'], error=result,
                                            reason=row['reason'], seconds=row.get('seconds')))

    retained = any(map(correct, entry['candidates'])) or any(
        correct(h['error']) for r in entry['comparisons'] for h in r['hypotheses'])
    if not search['complete']:
        label = 'incomplete'
    elif reference is None:
        label = 'unknown'
    elif correct(entry.get('recovery')):
        label = 'correct_commit'
    elif not retained:
        if entry['correct_seeds'] or entry['correct_refined']:
            label = 'filtered'
        else:
            # Legacy gravity search does not always trace individual seeds.
            label = 'no_generation' if proposals or directional else 'unknown'
    elif entry.get('decision') and not correct(entry['decision']):
        label = 'wrong_choice'
    elif entry.get('recovery'):
        label = 'wrong_commit'
    else:
        label = 'insufficient'
    return dict(entry, classification=label)


def candidate_summary(path, truth, prior):
    """Check all query identities, score decisions through the first recovery only."""
    from collections import Counter
    params = c.read_json(path/'params.json')
    extrinsic = np.eye(4)
    extrinsic[:3,:3] = np.reshape(params['/laserMapping/extrin_calib/extrinsic_R'], (3,3))
    extrinsic[:3,3] = params['/laserMapping/extrin_calib/extrinsic_T']
    lidar_imu = np.linalg.inv(c.rigid(extrinsic))
    directional = params.get('/laserMapping/localization/direction_check_en', False)
    records = [json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]
    progress = [r for r in records if r['kind']=='progress']
    starts = {}
    for i, p in enumerate(progress):
        if p['state']=='RELOCALIZING':
            starts.setdefault(p['attempt'], i)
    images = {r['ns'] for r in records if r['kind']=='image'}
    correction = sum(round(params.get('/laserMapping/time_offset/'+key, 0)*c.NS)
                     for key in ('img_time_offset','exposure_time_init'))
    bindings = {int(p.stem):read(p) for p in (path/'queries').glob('*.yaml')}
    _check_queries(path, progress, [dict(id=i) for i in sorted(bindings)])
    trace = path/'verification.jsonl'
    lines = trace.read_text().splitlines() if trace.exists() else []
    events = [json.loads(line) for line in lines]
    attempts = {}
    recovered = None
    for i, row in enumerate(events):
        key, kind = row['attempt'], row['event']
        if kind == 'launch':
            if key in attempts or key not in bindings:
                raise ValueError('duplicate or unbound launch')
            binding = bindings[key]
            if (row['epoch'] != progress[starts[key]]['epoch'] or
                    abs(row['stamp']-binding['launch_stamp']) >= 1e-6 or
                    abs(row['anchor_stamp']-binding['anchor_stamp']) >= 1e-6):
                raise ValueError('launch epoch or timestamp mismatch')
            attempts[key] = [row]
            continue
        if key not in attempts:
            raise ValueError('verification event without launch')
        rows = attempts[key]
        if rows[-1]['event']=='cancel' or key != next(reversed(attempts)):
            raise ValueError('late verification after cancel or new launch')
        if any(row[k] != rows[0][k] for k in ('session','epoch')):
            raise ValueError('verification generation mismatch')
        if (kind in ('search','compare','decision') and
                abs(row['anchor_stamp']-rows[0]['anchor_stamp']) >= 1e-6):
            raise ValueError('verification anchor mismatch')
        if kind in ('compare','final','recovery') and not rows[0]['stamp'] < row['stamp'] <= row['boundary']+2e-6:
            raise ValueError('verification outside sensor prefix')
        if kind == 'compare' and row['visual_sources'] != [-1,-1]:
            a, b = row['visual_sources']
            if not (a in images and b in images and a < b and
                    (a+correction)/c.NS > rows[0]['stamp'] and (b+correction)/c.NS <= row['stamp']+2e-6):
                raise ValueError('missing, repeated or out-of-prefix visual sources')
        if kind == 'recovery' and recovered is None:
            recovered = i
        rows.append(row)
    if list(attempts) != sorted(bindings):
        raise ValueError('missing or reordered launch evidence')
    for key, rows in attempts.items():
        kinds = [r['event'] for r in rows if r['event']!='skip']
        cancelled = (kinds == ['launch','cancel'] and
                     not any(p['attempt']==key and p['state'] in ('VERIFYING','RECOVERING','TRACKING')
                             for p in progress))
        in_flight = (key == next(reversed(attempts)) and kinds == ['launch'] and
                     all(p['state']=='RELOCALIZING' and p['attempt']==key
                         for p in progress[starts[key]:]))
        if kinds.count('search') != 1 and not cancelled and not in_flight:
            raise ValueError('missing or duplicate search evidence')
    schedule = dict(counts=dict(Counter(e['event'] for e in events)),
                    running_peak=max((e['running'] for e in events), default=0),
                    pending_peak=max((e['pending'] for e in events), default=0),
                    replaced=max((e['replaced'] for e in events), default=0),
                    skipped=max((e['skipped'] for e in events), default=0))
    prefix = {}
    for row in events[:None if recovered is None else recovered+1]:
        prefix.setdefault(row['attempt'], []).append(row)
    results = [_candidate_attempt(rows, truth, prior, lidar_imu, directional)
               for rows in prefix.values()]
    return dict(launches=len(attempts), schedule=schedule, prefix=results,
                first_recovery_ns=None if recovered is None else c.ns(events[recovered]['stamp']),
                counts=dict(Counter(r['classification'] for r in results)))
