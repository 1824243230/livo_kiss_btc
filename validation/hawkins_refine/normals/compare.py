"""Check C5 replay diagnostics without reading any held-out trajectory."""
import csv
import hashlib
import math
import sys
from pathlib import Path
import yaml


def load(directory):
    summary = yaml.safe_load((directory / 'offline_summary.yaml').read_text())
    assert summary['variant'] == 'C5' and summary['complete']
    assert summary['holdout']['training_overlap'] == 0
    for file in ['holdout.csv', 'observability.csv']:
        assert hashlib.sha256((directory / file).read_bytes()).hexdigest() == summary['sha256'][file]
    with (directory / 'holdout.csv').open() as stream:
        held = {(row['scan_header_ns'], row['index']): float(row['residual_m'])
                for row in csv.DictReader(stream) if row['residual_m'] != ''}
    assert len(held) == summary['holdout']['covered']
    with (directory / 'observability.csv').open() as stream:
        support = {(int(row['round']), row['begin_ns']): float(row['trace_plane'])
                   for row in csv.DictReader(stream) if row['mode'] == '0'}
    assert len(support) == sum(item['joint_windows'] for item in summary['iterations'])
    return summary, held, support


def main(previous, current):
    old, old_held, old_support = load(previous)
    new, new_held, new_support = load(current)
    assert old['input_sha256'] == new['input_sha256']
    assert old['holdout']['sha256'] == new['holdout']['sha256']
    assert len(new['iterations']) == len(old['iterations']) == 2
    assert old_support.keys() == new_support.keys()
    for metric in ('plane_sha256','vision_sha256','association_sha256','plane_observations',
                   'plane_normal_observations','inertial_intervals','cross_window_accepted'):
        assert old['iterations'][0][metric] == new['iterations'][0][metric]
    print('old', previous, 'current', current)
    print('same inputs and held-out identities. First association hash',
          new['iterations'][0]['association_sha256'])
    for i, step in enumerate(new['iterations'], 1):
        raw = step['plane_normal_observations']
        grouped = step['normal_groups']
        correlated = step['normal_correlated_observations']
        effective = step['normal_effective_observations']
        maximum = step['normal_max_group_size']
        assert 0 < effective <= grouped <= raw == step['plane_observations']
        multigroups = grouped - (raw - correlated)
        assert 0 <= 2 * multigroups <= correlated <= multigroups * maximum
        print('round', i, 'raw', raw, 'correlated', correlated, 'groups', grouped,
              'multiple-member groups', multigroups, 'max group size', maximum,
              'nominal effective count', round(effective, 3),
              'information reduction %.2f%%' % ((1 - effective / raw) * 100))
        print('trusted keyframes', old['iterations'][i-1]['trusted_keyframes'], '->',
              step['trusted_keyframes'], 'cross windows', step['cross_window_accepted'])
    first = [k for k in old_support if k[0] == 1]
    print('first-round windows', len(first),
          'mean trace after Schur elimination (range and normal jointly, robust)',
          sum(old_support[k] for k in first) / len(first), '->',
          sum(new_support[k] for k in first) / len(first))
    common = sorted(old_held.keys() & new_held.keys())
    print('held-out support', len(old_held), '->', len(new_held), 'of', new['holdout']['points'])
    print('common support', len(common), 'range RMSE m',
          math.sqrt(sum(old_held[k]**2 for k in common) / len(common)), '->',
          math.sqrt(sum(new_held[k]**2 for k in common) / len(common)))


if __name__ == '__main__':
    main(*(Path(path) for path in sys.argv[1:]))
