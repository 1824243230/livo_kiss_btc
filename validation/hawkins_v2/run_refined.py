#!/usr/bin/python3
"""Focused C5/L6 experiment. Uses the original sensor contract, scoring and verification."""
import argparse
import os
from pathlib import Path
import sys
import yaml

import run_degenerate as base
from run_degenerate import dc, digest, new_run, read, require, save, seal, check_seal


def check_normals(iterations):
    require(len(iterations) == 2, 'expected two rounds of association')
    for row in iterations:
        n = row['plane_normal_observations']
        groups = row['normal_groups']
        shared = row['normal_correlated_observations']
        largest = row['normal_max_group_size']
        multiple = groups - (n - shared)
        require(all(type(i) is int for i in (n, groups, shared, largest)) and
                0 < groups <= n and 0 <= shared <= n and
                ((shared == 0 and groups == n and largest == 1) or
                 (multiple > 0 and largest >= 2 and
                  largest + 2*(multiple-1) <= shared <= multiple*largest)) and
                0 < row['normal_effective_observations'] <= groups+1e-6,
                'inconsistent normal information')


def check_trials(names):
    require(names == list(base.TRIALS), 'expected every registered start once, in order')


def plan():
    return dict(protocol='hawkins-refined-v1', profile=dc.plan()['profiles']['C5'],
                modes=dc.plan()['modes']['L6'], trials=base.TRIALS, lock=digest(dc.LOCK),
                threads=dc.old.THREADS, offline=digest(Path(base.OFFLINE)),
                core=digest(base.LIB/'liboffline_mapping_core.so'))


def mapping(root):
    out = new_run(root/'mapping')
    dc.old.freeze(out, mapping_only=True)
    group = new_run(out/'C5')
    save(group/'profile.json', plan()['profile'])
    target = group/'mapping'
    cmd = base.isolated(group)+[base.OFFLINE, '--manifest', base.MANIFEST,
                                '--output', target, '--profile', group/'profile.json']
    require(base.invoke(group/'solve.log', cmd) == 0, 'offline solve failed')
    dc.old.command(group/'verify.log', [base.OFFLINE, '--verify', str(target)])
    checked_map(root)
    seal(out)


def checked_map(root):
    group = root/'mapping/C5'
    for action in ['solve', 'verify']:
        require(read(group/(action+'.command.json'))['exit'] == 0, 'missing solve or reload')
    doc = base.read_mapping(root, 'C5')
    check_normals(doc['iterations'])
    return doc


def runtime():
    record = base.runtime()
    record['sha256'][Path(__file__).name] = digest(Path(__file__))
    return record


def localization(root):
    check_seal(root/'mapping')
    checked_map(root)
    out = new_run(root/'localization')
    save(out/'runtime.json', runtime())
    base.prepare_assets(root, 'C5')
    assets = dc.assets_for(root, 'C5')
    folder = new_run(out/'C5/L6')
    settings = folder/'profile.yaml'
    settings.write_text(yaml.safe_dump(dc.profile('L6', assets)))
    save(folder/'binding.json', dict(mode='L6', assets=assets, profile_sha256=digest(settings),
                                     starts=base.TRIALS))
    names = []
    for name in base.TRIALS:
        cmd = base.ROS+[sys.executable, base.HERE/'run_degenerate.py',
                        'take', '--folder', folder, '--name', name]
        require(base.invoke(folder/(name+'.log'), cmd) == 0, 'capture failed '+name)
        base.validate_trial(folder, name)
        names.append(name)
    save(out/'trials.json', names)
    seal(out)


def summarize(root):
    import numpy as np
    import audit_sensor_input
    import verify
    import score_degenerate as scorer

    out = root/'localization'
    folder = out/'C5/L6'
    check_seal(root/'mapping')
    check_seal(out)
    require(read(out/'runtime.json') == runtime(), 'program drift')
    require(read(root/'mapping/mapping_inputs.json')['audit'] == base.audit_outbound(base.HERE),
            'changed outbound inputs')
    doc = checked_map(root)
    assets = dc.assets_for(root, 'C5')
    require(assets == read(folder.parent/'assets/binding.json'), 'changed assets')
    names = read(out/'trials.json')
    check_trials(names)
    signature = None
    for name in names:
        require(read(folder/(name+'.command.json'))['exit'] == 0, 'launch failed')
        observed = base.validate_trial(folder, name)
        require(signature in (None, observed), 'settings drift')
        signature = observed
        trial = folder/'localization'/name
        data, camera = audit_sensor_input.read_mapper(trial/'launch.log')
        require(data == audit_sensor_input.read_observer(trial/'events.jsonl') and
                not camera['queue_evictions'], 'incomplete sensor receipts '+name)

    truth = scorer.Reference(scorer.REFERENCE)
    gyro = scorer.read_gyro(base.HERE/'input/outbound.bag')
    expected = list(map(int, scorer.c.read_tum(base.B_RAW).times))
    require(len(expected) == 1275, 'wrong source frame count')
    trajectory = Path(assets['trajectory'])
    maps = {label: scorer.score_mapping(path, truth, expected, gyro)
            for label, path in [('B',base.B_RAW), ('C5',trajectory)]}
    comparison = scorer.guarded_comparison(maps['B'], maps['C5'], expected)
    prior = scorer.Outbound(trajectory, truth)
    inverse = (np.linalg.inv(prior.transform), prior.poses, prior.reference)
    loc = dict(denominator=4, passed=0, wrong_count=0, overflows=0, trials={})
    for name in names:
        trial = folder/'localization'/name
        queues = base.queue_stats(trial)
        overflow = sum(n for k,n in queues.items() if k.endswith('_drops'))
        rec = scorer.score_trial(trial, truth, prior, assets['identity'], input_overflow=overflow)
        require(rec['evidence_complete'], 'incomplete evidence '+name)
        rec['queues'] = queues
        rec['candidates'] = scorer.candidate_summary(trial, truth, prior)
        verify.check_trial(folder, name, base.TRIALS[name], rec, truth, dc.old.TOPICS, inverse, base.HERE)
        loc['trials'][name] = rec
        loc['passed'] += int(rec['metrics']['verdict'] == 'PASS')
        loc['wrong_count'] += rec['wrong_count']
        loc['overflows'] += overflow
    performance = base.performance({'C5': comparison}, {'C5': {'L6': loc}})
    return dict(maps=maps, mapping=doc, comparison=comparison, localization=loc,
                reference_sha256=digest(scorer.REFERENCE), performance_met=performance,
                exit=int(not performance))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('mapping', 'localization', 'score', 'audit'))
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    os.environ.update(dc.old.THREADS)
    root = args.run.absolute()
    require(__debug__ and root.resolve() == root, 'aliased run or disabled checks')
    dc.baseline(dc.LOCK)
    if args.action == 'mapping':
        dc.fresh(root)
        save(root/'plan.json', plan())
        mapping(root)
        return 0
    require(read(root/'plan.json') == plan(), 'plan or offline program drift')
    if args.action == 'localization':
        localization(root)
        return 0
    if args.action == 'score':
        result = summarize(root)
        save(root/'results.json', result)
        seal(root)
        print('performance_met', result['performance_met'], 'score exit', result['exit'])
        return result['exit']
    import verify
    check_seal(root)
    result = read(root/'results.json')
    verify.same(result, summarize(root), 'recomputed focused trial')
    print('audit PASS, recorded score exit', result['exit'])
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception:
        import traceback
        traceback.print_exc()
        sys.exit(2)
