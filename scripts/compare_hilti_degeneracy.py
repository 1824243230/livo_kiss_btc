#!/usr/bin/python3
"""Compare audited exp18 replays using the first run's longest map pause.

Pass the baseline directory first, followed by any number of candidates.
Also pool motion errors across baseline pauses of at least 200 ms.
Each run gets one rigid alignment on all 766 measured reference poses.
The slow-motion diagnostic covers [49, 61) s after the first estimated slice.
"""
import argparse
import re
from collections import Counter
from pathlib import Path

import numpy as np
import yaml

import evaluate_hilti_frontend as frontend
import ncd_common as c


def format_rmse(errors):
    if not len(errors):
        return 'no GT'
    position, angle = frontend.rmse(errors)
    return f'{100*position:.4f} cm / {angle:.4f} deg'


def relative_errors(track, gt, mask):
    """Measure motion since the first reference pose inside the chosen interval."""
    times = gt.times[mask]
    if len(times) < 2:
        return np.empty((0, 2))
    ref = gt.poses[mask]
    ref_origin = np.linalg.inv(ref[0])
    est_origin = np.linalg.inv(track.at(times[0]))
    return np.array([c.errors(ref_origin @ pose, est_origin @ track.at(t))
                     for t, pose in zip(times[1:], ref[1:])])


def pauses(times, admitted):
    """Yield elapsed time since the last insertion and the blocked rows only."""
    first = 0
    for i, (stamp, accepted) in enumerate(zip(times, admitted)):
        if accepted:
            first = i + 1
        elif i + 1 == len(times) or admitted[i + 1]:
            yield stamp - times[max(0, first - 1)], slice(first, i + 1)


def longest_pause(times, admitted):
    return max(pauses(times, admitted), key=lambda pair: pair[0], default=(0, None))[1]


def pause_coverage(stamps, admitted, truth_times):
    """Keep every 200 ms pause for map counts, resetting the motion origin each time."""
    slices, masks = [], []
    for elapsed, interval in pauses(stamps, admitted):
        if elapsed < 200_000_000:
            continue
        slices.append(interval)
        mask = (truth_times >= stamps[interval.start]) & (truth_times <= stamps[interval.stop - 1])
        if mask.sum() >= 2:
            masks.append(mask)
    return slices, masks


def mark_recoveries(rows, log):
    """Associate explicit recovery messages with admitted slices by exposure time."""
    marker = '[ SA-RECOVERY ]'
    if marker not in log:
        return
    times = re.findall(r'\[ SA-RECOVERY \] scan=\d+ time=(\d+\.\d+) supports=\d+', log)
    if len(times) != log.count(marker):
        raise ValueError('incomplete SA-RECOVERY message')
    stamps = np.array([int(r['stamp_ns']) for r in rows])
    for t in times:
        # The C++ logger prints seconds to six decimal places.
        stamp = c.ns(t)
        i = np.searchsorted(stamps, stamp - 1000)
        if (i == len(rows) or stamps[i] > stamp + 1000 or rows[i]['admitted'] != '1'
                or rows[i].get('recovered')):
            raise ValueError(f'unmatched or duplicate SA-RECOVERY message at {t}')
        rows[i]['recovered'] = True
    for row in rows:
        row.setdefault('recovered', False)


def support_summary(rows):
    if not rows:
        return 'no slices'
    reasons = Counter(r['reason'] for r in rows if r['admitted'] == '0')
    gate = np.array([float(r['gate0']) for r in rows])
    if not np.all((gate >= 0) & (gate <= 1)):
        raise ValueError('invalid minimum gate weight')
    quality = np.array([float(r['visual_q']) for r in rows])
    if not np.all((quality >= 0) & (quality <= 1)):
        raise ValueError('invalid visual quality')
    recovery = ''
    if 'recovered' in rows[0]:
        recovery = f" SA-RECOVERY={sum(r['recovered'] for r in rows)}"
    supports = np.median([int(r['plane_supports']) for r in rows])
    blocked = sum(reasons.values())
    counts = ''.join(f' {key}={count}' for key, count in reasons.most_common())
    return (f'admitted={len(rows)-blocked}/{len(rows)} median_supports={supports:g} '
            f'gate0<0.05={np.count_nonzero(gate < .05)} blocked={blocked}{counts}'
            f' q=0 ({np.count_nonzero(quality == 0)}) q>=0.05 ({np.count_nonzero(quality >= .05)}){recovery}')


def compare(runs, gt):
    output = []
    baseline = None
    for directory in runs:
        track = c.read_tum(directory / 'raw_trajectory.tum')
        rows = []

        def collect(row):
            fields = ('stamp_ns', 'admitted', 'reason', 'gate0', 'plane_supports', 'visual_q')
            rows.append({k: row[k] for k in fields})

        init, _, (p95, p99), peak, pause, end_pause = frontend.audit(directory, track, on_observation=collect)
        mark_recoveries(rows, (directory / 'launch.log').read_text(errors='replace'))
        params = yaml.safe_load((directory / 'params.yaml').read_text())
        if not params['/laserMapping/saif/observability_en']:
            raise ValueError(f'{directory} requires directional admission checks')
        mode = 'LIO' if params['/laserMapping/saif/force_lio_only_en'] else 'LIVO'
        # audit verifies the complete digest for each initialization length.
        # Matching digests allow the same row slice to be used for every run.
        identity = mode, frontend.INPUT_SHA[init]
        if baseline is None:
            baseline = identity
            output.append(f'{mode} init={init} input_sha256={baseline[1]}')
            accepted = [r['admitted'] == '1' for r in rows]
            weak = longest_pause(track.times, accepted)
            if weak is not None:
                start = int(rows[weak.start]['stamp_ns'])
                end = int(rows[weak.stop-1]['stamp_ns'])
                mask = (gt.times >= start) & (gt.times <= end)
                output.append(f'Baseline blocked slices [{start}, {end}] ns, GT samples={mask.sum()}')
            else:
                output.append('Baseline has no blocked slices.')
            stamps = np.array([int(r['stamp_ns']) for r in rows])
            start, end = stamps[0] + 49 * c.NS, stamps[0] + 61 * c.NS
            slow = slice(*np.searchsorted(stamps, [start, end]))
            slow_mask = (gt.times >= start) & (gt.times < end)
            output.append(f'Slow interval [49, 61) s from first slice [{start}, {end}) ns, '
                          f'GT samples={slow_mask.sum()}')
            spans, masks = pause_coverage(stamps, accepted, gt.times)
            output.append(f'Baseline pauses >=200 ms={len(spans)}, with motion GT={len(masks)}, '
                          f'relative samples={sum(m.sum()-1 for m in masks)}')
            intervals = [('slow', slow, slow_mask)]
            if weak is not None:
                intervals.append(('weak', weak, mask))
        elif identity != baseline:
            raise ValueError(f'{directory} differs from the baseline mode or input slices')

        errors = frontend.aligned_errors(track, gt)
        flag = ' REVIEW' if peak > 10 or pause > 5 else ''
        output.append(f'{directory}{flag}')
        output.append(f'  RMSE all={format_rmse(errors)}  first100={format_rmse(errors[:100])}  '
                      f'last666={format_rmse(errors[100:])}')
        output.append(f'  frontend P95/P99={p95:.3f}/{p99:.3f} ms  peak={peak:.3f} m/s  '
                      f'max/end pause={pause:.3f}/{end_pause:.3f} s  '
                      f'no GT tail={(track.times[-1]-gt.times[-1])/c.NS:.3f} s')
        output.append(f'  full  {support_summary(rows)}')
        if spans:
            pooled = np.vstack([relative_errors(track, gt, m) for m in masks]) if masks else []
            blocked_rows = [row for span in spans for row in rows[span]]
            output.append(f'  pauses  relative={format_rmse(pooled)}  {support_summary(blocked_rows)}')
        for label, interval, gt_mask in intervals:
            motion = relative_errors(track, gt, gt_mask)
            output.append(f'  {label}  RMSE={format_rmse(errors[gt_mask])}  '
                          f'relative={format_rmse(motion)}  {support_summary(rows[interval])}')
    return '\n'.join(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+', help='baseline first, then candidates')
    parser.add_argument('--truth', type=Path, default=frontend.TRUTH)
    args = parser.parse_args()
    try:
        gt = frontend.anchors(c.read_tum(args.truth), None)
        print(compare(args.runs, gt))
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
