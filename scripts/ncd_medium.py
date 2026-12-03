"""Classify external replay attempts using sensor-time evidence."""
from bisect import bisect_right
import numpy as np
import ncd_common as c


def clock_issue(sim_time, start, end, wait, events, wall_end):
    if sim_time is not True:
        return 'use_sim_time is false'
    if wait<=0 or end<=start:
        return 'invalid clock check configuration'
    running=False
    last_change=None
    last_value=None
    progressed=False
    for wall,kind,value in events:
        if running and last_change is not None and wall-last_change>wait:
            return 'clock stalled after resume'
        if kind=='resume':
            running=True
            last_change=wall
        elif kind in ('pause','end'):
            running=False
        elif kind=='clock' and running:
            if not np.isfinite(value) or not start<=value<=end or value<=0:
                return 'clock outside selected bag interval'
            if last_value is not None and value<last_value:
                return 'clock rollback'
            if value!=last_value:
                progressed |= last_value is not None
                last_change=wall
                last_value=value
    if running and wall_end-last_change>wait:
        return 'clock stalled'
    return None if progressed else 'missing advancing clock'


def score_tracking(progress, samples, error_at):
    result={'verdict':'INSUFFICIENT','first_correct_s':None,'false_fixes':[],
            'stable_s':0.,'sample_count':0,'unscorable':0}
    if not progress:
        return dict(result, reason='missing processing progress')
    epochs={}
    for p in progress:
        if p['ns']<=0: continue
        series=epochs.setdefault(p['epoch'],[])
        if series and p['ns']<series[-1]['ns']:
            return dict(result,reason='nonmonotone progress within epoch')
        series.append(p)
    if not epochs:
        return dict(result,reason='no processed scan')
    first=next(iter(epochs))
    origin=epochs[first][0]['ns']
    result.update(origin_ns=origin,epoch=first,last_state=progress[-1]['state'])
    indexes={ep:[p['ns'] for p in seq] for ep,seq in epochs.items()}
    good=[]
    errs=[]
    valid_slots=set()
    for t,ep,estimate in sorted(samples,key=lambda r:(r[1],r[0])):
        if ep not in epochs:
            result['unscorable']+=1
            continue
        stamps=indexes[ep]
        i=bisect_right(stamps,t)-1
        if i<0 or t>stamps[-1] or t-stamps[i]>500_000_000:
            result['unscorable']+=1
            continue
        p=epochs[ep][i]
        if not p['valid'] or p['state']!='TRACKING':
            result['unscorable']+=1
            continue
        error=error_at(t,estimate)
        if error is None:
            result['unscorable']+=1
            good.append((ep,t,False))
            continue
        errs.append(error)
        valid_slots.add((ep,(t-epochs[ep][0]['ns'])//500_000_000))
        result['sample_count']+=1
        ok=error[0]<=.5 and error[1]<=5
        good.append((ep,t,ok))
        if not ok:
            result['false_fixes'].append(dict(ns=t,epoch=ep,translation_m=error[0],rotation_deg=error[1]))
    span=sum(s[-1]['ns']-s[0]['ns'] for s in epochs.values())
    slots=sum(1+(s[-1]['ns']-s[0]['ns'])//500_000_000 for s in epochs.values())
    result['valid_coverage']=len(valid_slots)/slots
    result['processed_duration_s']=span/c.NS
    result['errors_p50_p95']=np.percentile(errs,[50,95],axis=0).tolist() if errs else None
    if result['false_fixes']:
        return dict(result,verdict='FAIL',reason='published valid pose outside tolerance')
    # Progress is independently recorded. A TRACKING interval without corresponding
    # pose evidence cannot prove that the algorithm failed to localize.
    missing=[]
    for ep,series in epochs.items():
        pose_times=np.array([t for e,t,_ in good if e==ep],dtype=np.int64)
        valid_times={p['ns'] for p in series if p['valid'] and p['state']=='TRACKING'}
        observed={(t-series[0]['ns'])//500_000_000 for t in pose_times}
        required={(t-series[0]['ns'])//500_000_000 for t in valid_times}
        missing.extend((ep,int(i)) for i in sorted(required-observed))
    result['missing_tracking_bins']=missing
    invalid=[p['ns'] for p in epochs[first] if not p['valid'] or p['state']!='TRACKING']
    first_good=[(t,ok) for ep,t,ok in good if ep==first]
    for i,(start,ok) in enumerate(first_good):
        if not ok: continue
        elapsed=(start-origin)/c.NS
        if result['first_correct_s'] is None:
            result['first_correct_s']=elapsed
        if elapsed>30: break
        previous=start
        for t,valid in first_good[i+1:]:
            if (not valid or t-previous>500_000_000 or
                    bisect_right(invalid,t)>bisect_right(invalid,start)):
                break
            previous=t
            result['stable_s']=max(result['stable_s'],(t-start)/c.NS)
            if t-start>=5*c.NS:
                if result['unscorable'] or missing:
                    return dict(result,reason='unscorable published poses')
                result['stable_start_s']=elapsed
                return dict(result,verdict='PASS',reason='correct stable tracking')
    if len(epochs)>1 or epochs[first][-1]['ns']-origin<35*c.NS or result['unscorable'] or missing:
        return dict(result,reason='epoch reset, short observation or missing pose reference')
    return dict(result,verdict='FAIL',reason='no confirmed five-second tracking window within deadline')


def aggregate(eligible, attempts):
    eligible=list(dict.fromkeys(eligible))
    chosen={}
    for r in attempts:
        if r['start'] in eligible and r['verdict'] in ('PASS','FAIL'):
            chosen.setdefault(r['start'],r)
    successes=sum(r['verdict']=='PASS' for r in chosen.values())
    false_fixes=[dict(start=r['start'],event=e) for r in attempts
                 if r['verdict']!='ENV_ERROR' for e in r.get('false_fixes',[])]
    rate=successes/len(eligible) if eligible else None
    missing=[k for k in eligible if k not in chosen]
    full_observed=any(r.get('plan')=='full' and r['verdict'] in ('PASS','FAIL') for r in attempts)
    if false_fixes:
        verdict='FAIL'
    elif len(eligible)>=3 and not missing and rate<.8:
        verdict='FAIL'
    elif len(eligible)<3 or missing or not full_observed:
        verdict='INSUFFICIENT'
    else:
        verdict='PASS' if rate>=.8 else 'FAIL'
    return dict(verdict=verdict,eligible=len(eligible),successes=successes,success_rate=rate,
                missing=missing,full_observed=full_observed,false_fixes=false_fixes,attempts=attempts)
