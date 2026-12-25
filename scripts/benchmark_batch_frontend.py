#!/usr/bin/python3
"""Run robust LIVO on Hilti exp18 or NCD cam0, or compare existing runs.

    source devel/setup.bash
    /usr/bin/python3 -B scripts/benchmark_batch_frontend.py hilti outputs/exp1 baseline candidate.yaml
    /usr/bin/python3 -B scripts/benchmark_batch_frontend.py hilti outputs/exp1 --score-only baseline candidate

Use a separate output root for each sequence. Each YAML overlays the robust
profile independently. Hilti summaries include the archived recommended
profile's fixed pauses. degeneracy.txt uses the first variant's pauses.
"""
import argparse
import csv
import hashlib
from itertools import zip_longest
from pathlib import Path
import re
import shlex
import subprocess
import sys

import numpy as np
import yaml

import audit_sensor_input as audit
import compare_hilti_degeneracy as pauses
import evaluate_hilti_frontend as hilti
import ncd_common as c

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'src/yh_livo/config'
REFERENCE = ROOT / 'validation/dataset_20261217_1057'
sys.path.insert(0, str(REFERENCE / 'tools'))
import score as scoring

# Keep the robust control fixed. ROS accepts unknown private parameters silently.
BATCH_OPTIONS = {
    'dynamic_parallel_en', 'parallel_min_points', 'parallel_full_points', 'reuse_workspace_en',
    'query_cache_en', 'batch_profile_en', 'sparse_plane_en', 'adaptive_batches_en', 'batch_cauchy_en',
    'batch_min_ms', 'batch_max_ms', 'batch_max_translation_m', 'batch_max_rotation_rad',
    'batch_weak_weight', 'batch_min_supports', 'imu_midpoint_en', 'compact_support_en',
}


def check_options(options):
    for key, value in options.items():
        if key not in BATCH_OPTIONS:
            raise ValueError(f'unknown batch benchmark option lio/{key}')
        if key.endswith('_en'):
            if not isinstance(value, bool):
                raise ValueError(f'lio/{key} must be a boolean')
        elif key in ('parallel_min_points', 'parallel_full_points', 'batch_min_supports'):
            if type(value) is not int or value < 1:
                raise ValueError(f'lio/{key} must be a positive integer')
        elif type(value) not in (int, float) or not np.isfinite(value) or value <= 0:
            raise ValueError(f'lio/{key} must be a positive finite number')
    if options.get('parallel_min_points', 128) > options.get('parallel_full_points', 1024):
        raise ValueError('parallel_min_points exceeds parallel_full_points')
    if options.get('batch_min_ms', 1.) > options.get('batch_max_ms', 15.):
        raise ValueError('batch_min_ms exceeds batch_max_ms')
    if options.get('batch_weak_weight', 1.) > 1.:
        raise ValueError('batch_weak_weight must be at most one')


def profile(path):
    base = yaml.safe_load((CONFIG / 'hilti_exp18_robust_livo.yaml').read_text())
    if path is not None:
        extra = yaml.safe_load(path.read_text())
        if not isinstance(extra, dict) or set(extra) != {'lio'} or not isinstance(extra['lio'], dict):
            raise ValueError(f'{path} must contain a single lio parameter group')
        check_options(extra['lio'])
        base['lio'].update(extra['lio'])
    return base


def verify_profile(directory, params):
    """Check what roslaunch loaded against both the control and the saved overlay."""
    control = profile(None)
    path = directory / 'profile.yaml'
    # Historical robust runs have only params.yaml.
    saved = yaml.safe_load(path.read_text()) if path.exists() else control
    options = {k: v for k, v in saved['lio'].items() if k not in control['lio']}
    check_options(options)
    control['lio'].update(options)
    if saved != control:
        raise ValueError(f'robust settings changed at {directory}')
    for group, settings in control.items():
        for key, value in settings.items():
            name = f'/laserMapping/{group}/{key}'
            if params.get(name) != value:
                raise ValueError(f'{name} differs from the saved profile at {directory}')
    for key in BATCH_OPTIONS - options.keys():
        if f'/laserMapping/lio/{key}' in params:
            raise ValueError(f'undeclared lio/{key} at {directory}')
    return options


def launch_args(group, directory):
    source = c.read_json(REFERENCE / 'provenance' / f'{group}_input.json')
    bag = ROOT / source['path']
    if bag.stat().st_size != source['bytes']:
        raise ValueError(f'Unexpected recording size for {bag}')
    if group == 'hilti':
        args = ['hilti_exp18.launch', 'robust_livo:=true']
    else:
        args = ['mapping_livo_loop.launch', f'params_file:={CONFIG}/ncd.yaml',
                f'camera_params_file:={CONFIG}/camera_ncd.yaml', 'calibration_id:=ncd2021_c1',
                f'frontend_profile_file:={REFERENCE}/tools/ncd_directional.yaml',
                f'seq_name:=benchmark_{group}_robust', 'img_rate_hz:=0', 'save_pcd:=false']
    return ['yh_livo', *args, f'direct_bag_path:={bag}', f'output_dir:={directory}',
            f'refinement_profile_file:={directory}/profile.yaml',
            'loop_enabled:=false', 'record_observations:=true', 'use_sim_time:=false']


def replay(group, directory, config):
    args = launch_args(group, directory)
    directory.mkdir(parents=True)
    print(f'Replaying {group} into {directory}', flush=True)
    (directory / 'profile.yaml').write_text(yaml.safe_dump(config))
    command = ['/usr/bin/python3', str(ROOT / 'src/yh_livo/tests/run_ros_test.py'),
               '--timeout', '1200', '--', 'roslaunch', '--skip-log-check', *args]
    (directory / 'command.sh').write_text(shlex.join(command) + '\n')
    with (directory / 'params.yaml').open('w') as output:
        subprocess.run(['roslaunch', '--dump-params', *args], stdout=output, check=True)
    with (directory / 'launch.log').open('w') as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    (directory / 'exit_code.txt').write_text(f'{result.returncode}\n')
    result.check_returncode()


def validate_rows(times, observations, quality, expected):
    """Match the archived synchronized slice digest, even for a single replay."""
    digest = hashlib.sha256()
    accepted, elapsed, points = [], [], []
    for t, row, q in zip_longest(times, observations, quality):
        if t is None or not row or not q or abs(int(row['stamp_ns']) - t) > 1000:
            raise ValueError('trajectory and observation logs disagree')
        # The quality CSV prints epoch seconds with 12 significant digits.
        if abs(c.ns(q['timestamp']) - t) > 5_001_000:
            raise ValueError(f'quality timestamp mismatch at {t}')
        if q['finite'] != '1' or (row['admitted'], q['map_blocked']) not in (('1', '0'), ('0', '1')):
            raise ValueError(f'invalid state or inconsistent admission at {t}')
        admitted = row['admitted'] == '1'
        if admitted and (row['solved'] != '1' or int(row['plane_supports']) < 6
                         or int(row['rank']) < 3 or int(row['observable_rank']) != 6):
            raise ValueError(f'insufficient directional support at {t}')
        accepted.append(admitted)
        elapsed.append(float(q['frontend_ms']))
        points.append(int(q['points']))
        digest.update((','.join(row[k] for k in hilti.INPUT_FIELDS) + '\n').encode())
    if not elapsed or not np.isfinite(elapsed).all() or min(elapsed) < 0:
        raise ValueError('invalid frontend timing')
    if digest.hexdigest() != expected:
        raise ValueError('synchronized camera, LiDAR or IMU inputs differ from the robust reference')
    return np.array(accepted), np.array(elapsed), points


MARKER = '[ SA-BATCH ]'
BATCH_ROW = re.compile(re.escape(MARKER) +
                       r' points=(\d+) workers=(\d+) association_ms=([\d.]+) hits=(\d+) sparse=(\d+)'
                       r' windows=(\d+) weak=(\d+) weighted=(\d+) target_ms=([\d.]+) cauchy=([\d.]+)(?![\w.])')


def batch_stats(text, points, options):
    """Count requested workers, not OS threads. SA-BATCH omits timestamps."""
    records = text.count(MARKER)
    if not options.get('batch_profile_en'):
        if records:
            raise ValueError('unexpected SA-BATCH records while profiling is disabled')
        return dict(profile_frames=0)
    rows = BATCH_ROW.findall(text)
    if not rows or len(rows) != records or records != len(points):
        raise ValueError(f'expected {len(points)} complete SA-BATCH records, got {len(rows)} of {records}')
    n, workers, elapsed, hits, sparse, windows, weak, weighted, target, cauchy = np.array(rows, dtype=float).T
    if not np.array_equal(n, points):
        raise ValueError('SA-BATCH point sequence differs from livo_quality.csv')
    if (not np.isfinite([elapsed, target, cauchy]).all() or np.any(weak > windows)
            or np.any(windows > n) or np.any(weighted > n) or np.any((weak == 0) & (weighted > 0))
            or np.any((workers < 1) | (workers > 4))):
        raise ValueError('invalid SA-BATCH counters or timing')
    for key, values in [('query_cache_en', hits), ('sparse_plane_en', sparse),
                        ('adaptive_batches_en', windows), ('batch_cauchy_en', cauchy)]:
        if not options.get(key) and np.any(values):
            raise ValueError(f'SA-BATCH activity despite disabled lio/{key}')
    if options.get('batch_weak_weight', 1.) == 1. and np.any(weighted):
        raise ValueError('unexpected weak-window weighting')
    # The robust control disables selective reassociation. The work count is
    # therefore the full downsampled cloud. Builds may cap the team below four.
    limit = workers.max()
    expected = np.full_like(n, limit)
    if options.get('dynamic_parallel_en'):
        expected[n < options.get('parallel_full_points', 1024)] = min(2, limit)
        expected[n < options.get('parallel_min_points', 128)] = 1
    if not np.array_equal(workers, expected):
        raise ValueError('worker requests disagree with the configured thresholds')
    stats = dict(profile_frames=records, association_mean_ms=float(elapsed.mean()),
                 cache_hits=int(hits.sum()), sparse_matches=int(sparse.sum()),
                 batch_windows=int(windows.sum()), weak_windows=int(weak.sum()),
                 weighted_points=int(weighted.sum()), cauchy_frames=int(np.count_nonzero(cauchy)))
    for count in range(1, 5):
        stats[f'workers_{count}'] = int(np.count_nonzero(workers == count))
    for p in (50, 95, 99):
        stats[f'association_p{p}_ms'] = float(np.percentile(elapsed, p))
    if np.any(windows):
        target = target[windows > 0]
        stats.update(target_min_ms=float(target.min()), target_p50_ms=float(np.median(target)),
                     target_max_ms=float(target.max()))
    return stats


def inspect_run(group, directory, reference):
    log = directory / 'launch.log'
    text = log.read_text(errors='replace')
    code = directory / 'exit_code.txt'
    if ('process has finished cleanly' not in text or 'DIRECT BAG ] finished:' not in text
            or (code.exists() and int(code.read_text()) != 0)):
        raise ValueError(f'incomplete replay at {directory}')
    params = yaml.safe_load((directory / 'params.yaml').read_text())
    options = verify_profile(directory, params)
    if (params['/laserMapping/loop_closure/enabled'] or params['/laserMapping/common/img_rate_hz']
            or not params['/laserMapping/saif/observability_en']
            or params.get('/laserMapping/saif/force_lio_only_en')
            or not params.get('/laserMapping/saif/scan_recovery_min_gate', 0) > 0):
        raise ValueError(f'expected robust LIVO at native sensor rates at {directory}')
    receipt = audit.check(REFERENCE / 'provenance' / f'{group}_input.json', log)
    if not receipt['native_input'] or not receipt['all_camera_frames_queued']:
        raise ValueError(f'sensor input mismatch at {directory}')
    track = c.read_tum(directory / 'raw_trajectory.tum')
    if len(track.times) != reference['poses'] or np.max(np.diff(track.times)) > c.MAX_GAP:
        raise ValueError(f'incomplete trajectory at {directory}')
    with (directory / 'observations.csv').open() as obs, (directory / 'livo_quality.csv').open() as quality:
        accepted, elapsed, points = validate_rows(track.times, csv.DictReader(obs), csv.DictReader(quality),
                                                  reference['slices_sha256'])
    longest = max((dt for dt, _ in pauses.pauses(track.times, accepted)), default=0)
    stats = dict(group=group, mode=directory.name, poses=len(track.times), admitted=int(accepted.sum()),
                 longest_pause_s=float(longest / c.NS), frontend_mean_ms=float(elapsed.mean()),
                 slices_sha256=reference['slices_sha256'], trajectory_sha256=c.sha(directory / 'raw_trajectory.tum'),
                 observations_sha256=c.sha(directory / 'observations.csv'))
    for p in (50, 95, 99):
        stats[f'frontend_p{p}_ms'] = float(np.percentile(elapsed, p))
    stats.update(batch_stats(text, points, options))
    return track, accepted, stats, options


def verify_equivalence(results, configs):
    """Require exact output equivalence within the runtime-only variants."""
    control = None
    for row, options in zip(results, configs):
        if any(options.get(k) for k in ('imu_midpoint_en', 'sparse_plane_en', 'batch_cauchy_en')):
            continue
        if options.get('adaptive_batches_en') and options.get('batch_weak_weight', 1.) < 1.:
            continue
        if control is None:
            control = row
            continue
        for key in ('trajectory_sha256', 'observations_sha256'):
            if row[key] != control[key]:
                raise ValueError(f"{row['mode']} changed {key} compared with {control['mode']}")


def fixed_pauses(track, accepted, truth, reference):
    """Score the original exp18 pauses even if the robust baseline already recovered."""
    errors = []
    admitted = count = 0
    with reference.open() as source:
        for row in csv.DictReader(source):
            if float(row['elapsed_ms']) < 200:
                continue
            first, last = int(row['first_blocked_ns']), int(row['last_blocked_ns'])
            mask = (track.times >= first - 1000) & (track.times <= last + 1000)
            if mask.sum() != int(row['slices']):
                raise ValueError('incomplete fixed pause coverage')
            count += int(mask.sum())
            admitted += int(accepted[mask].sum())
            # Reset the motion origin per segment. A segment without ground
            # truth still contributes to the map admission counts.
            errors.append(pauses.relative_errors(track, truth, (truth.times >= first) & (truth.times <= last)))
    pooled = np.vstack(errors)
    if not len(pooled):
        raise ValueError('no ground truth for the fixed pause intervals')
    position, angle = hilti.rmse(pooled)
    return dict(fixed_pause_slices=count, fixed_pause_admitted=admitted, fixed_pause_pairs=len(pooled),
                fixed_pause_rmse_pos_cm=100 * position, fixed_pause_rmse_rot_deg=angle)


def score(group, directories, out):
    reference = c.read_json(REFERENCE / 'analysis' / group / 'robust/metrics.json')
    if group == 'hilti':
        truth = hilti.anchors(c.read_tum(hilti.TRUTH), None)
    else:
        rig = c.base_imu(REFERENCE / 'provenance/halo.urdf.xacro')
        truth = c.read_gt(ROOT / 'data/ground_truth' / f'gt-nc-quad-{group.split("_")[0]}.csv', rig)
    results, configs = [], []
    for directory in directories:
        track, accepted, stats, options = inspect_run(group, directory, reference)
        configs.append(options)
        if group == 'hilti':
            stats.update(fixed_pauses(track, accepted, truth, REFERENCE / 'analysis/hilti/recommended/pauses.csv'))
        mask = (truth.times >= track.times[0]) & (truth.times <= track.times[-1])
        times, gt = truth.times[mask], truth.poses[mask]
        i, j = scoring.relative_pairs(times)
        if len(times) != reference['gt_used'] or len(i) != reference['rpe_pairs']:
            raise ValueError(f'ground truth coverage differs from reference at {directory}')
        est = np.stack([track.at(t) for t in times])
        fit = c.fit_rigid(est[:, :3, 3], gt[:, :3, 3])
        stats.update(gt_used=len(times), rpe_pairs=len(i))
        stats.update(scoring.stats_for(scoring.errors(gt, fit @ est)))
        motion = scoring.errors(np.linalg.inv(gt[i]) @ gt[j], np.linalg.inv(est[i]) @ est[j])
        stats.update(scoring.stats_for(motion, 'rpe1s_'))
        results.append(stats)
    verify_equivalence(results, configs)
    if group == 'hilti':
        (out / 'degeneracy.txt').write_text(pauses.compare(directories, truth) + '\n')
    c.write_json(out / 'summary.json', results)
    with (out / 'summary.csv').open('w', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=dict.fromkeys(k for row in results for k in row))
        writer.writeheader()
        writer.writerows(results)
    for row in results:
        print('{mode}  RMSE {rmse_pos_cm:.4f} cm / {rmse_rot_deg:.4f} deg  '
              '1s {rpe1s_rmse_pos_cm:.4f} cm / {rpe1s_rmse_rot_deg:.4f} deg  admitted {admitted}/{poses}  '
              'frontend mean/P50/P95/P99 {frontend_mean_ms:.3f}/{frontend_p50_ms:.3f}/'
              '{frontend_p95_ms:.3f}/{frontend_p99_ms:.3f} ms'.format(**row))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('sequence', choices=('hilti', 'easy', 'medium'))
    parser.add_argument('output', type=Path)
    parser.add_argument('variants', nargs='+', help='baseline or YAML files, run names for --score-only')
    parser.add_argument('--score-only', action='store_true')
    args = parser.parse_intermixed_args()
    group = 'hilti' if args.sequence == 'hilti' else args.sequence + '_cam0'
    out = args.output.resolve()
    names = args.variants if args.score_only else [Path(s).stem for s in args.variants]
    if len(set(names)) != len(names) or any(not name or name in ('.', '..') or
                                             Path(name).name != name for name in names):
        parser.error('expected distinct run names')
    directories = [out / name for name in names]
    if not args.score_only:
        if any(d.exists() for d in directories):
            parser.error('run already exists, use a fresh directory or --score-only')
        configs = [profile(None if v == 'baseline' else Path(v)) for v in args.variants]
        for directory, config in zip(directories, configs):
            replay(group, directory, config)
    score(group, directories, out)


if __name__ == '__main__':
    main()
