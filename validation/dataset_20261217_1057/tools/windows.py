#!/usr/bin/python3
"""Use only baseline map decisions to define the Hilti segments. No extrapolation."""
from score import HERE, OUTPUT, write_rows, c, hilti, pauses, csv, np

modes=['recommended','robust']
paths={key:HERE/'runs'/'hilti'/key for key in modes}
gt=hilti.anchors(c.read_tum(hilti.TRUTH),None)
(OUTPUT/'hilti_degeneracy.txt').write_text(pauses.compare(list(paths.values()),gt)+'\n')
rows={}
poses={}
for mode,d in paths.items():
    with (d/'observations.csv').open() as f:
        rows[mode]=list(csv.DictReader(f))
    poses[mode]=c.read_tum(d/'raw_trajectory.tum')
    pauses.mark_recoveries(rows[mode],(d/'launch.log').read_text(errors='replace'))
stamps=np.array([int(r['stamp_ns']) for r in rows['recommended']])
spans,_=pauses.pause_coverage(stamps,[r['admitted']=='1' for r in rows['recommended']],gt.times)
results=[]
for idx,span in enumerate(spans,1):
    start,end=stamps[span.start],stamps[span.stop-1]
    selection=(gt.times>=start)&(gt.times<=end)
    for mode in modes:
        sub=rows[mode][span]
        error=pauses.relative_errors(poses[mode],gt,selection)
        pos,rot=hilti.rmse(error) if len(error) else (None,None)
        results.append([idx,mode,(start-stamps[0])/c.NS,(end-stamps[0])/c.NS,(end-stamps[max(0,span.start-1)])/c.NS,
                        len(sub),sum(int(r['admitted']) for r in sub),sum(bool(r.get('recovered')) for r in sub),
                        sum(float(r['visual_q'])==0 for r in sub),int(selection.sum()),len(error),
                        100*pos if pos is not None else None,rot])
write_rows(OUTPUT/'hilti'/'blocked_intervals.csv',
           'segment,mode,first_blocked_s,last_blocked_s,baseline_pause_s,slices,admitted,direct_recoveries,q_zero,gt_samples,relative_samples,relative_pos_rmse_cm,relative_rot_rmse_deg'.split(','),results)
