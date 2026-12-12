"""Read only a scored and sealed C5/L6 batch. Global/nearest-anchor recall by launch."""
from pathlib import Path
import csv
import json
import sys

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'hawkins_v2'))
from run_degenerate import TRIALS, check_seal, require, read
from score_degenerate import Reference, REFERENCE, Outbound, c


def measure(root, output):
    check_seal(root)
    old = (root / 'scoring').is_dir()
    scores = read(root / ('scoring/results.json' if old else 'results.json'))
    trials = (scores['localization']['C5']['L6'] if old else scores['localization'])['trials']
    require(list(trials) == list(TRIALS) and scores['reference_sha256'] == c.sha(REFERENCE),
            'unexpected trials or reference')
    truth = Reference(REFERENCE)
    prior = Outbound(root/'mapping/C5/mapping/optimized_trajectory.tum', truth)
    records = []
    for name, trial in trials.items():
        folder = root/'localization/C5/L6/localization'/name
        params = read(folder/'params.json')
        imu_lidar = np.eye(4)
        imu_lidar[:3, :3] = np.reshape(params['/laserMapping/extrin_calib/extrinsic_R'], (3, 3))
        imu_lidar[:3, 3] = params['/laserMapping/extrin_calib/extrinsic_T']
        lidar_imu = np.linalg.inv(c.rigid(imu_lidar))
        events = [json.loads(s) for s in (folder/'verification.jsonl').read_text().splitlines()]
        searches = {e['attempt']: e for e in events if e['event'] == 'search'}
        for entry in trial['candidates']['prefix']:
            attempt = entry['attempt']
            query = yaml.safe_load((folder/'queries'/f'{attempt}.yaml').read_text())
            gravity = np.array(query['gravity'])
            record = dict(start=name, attempt=attempt, gravity=int(np.linalg.norm(gravity) > .99),
                          classification=entry['classification'], complete=int(entry.get('complete', False)))
            records.append(record)
            if attempt not in searches:
                continue
            event = searches[attempt]
            profile_ids = {s['level'] for s in event['stages']
                           if s['job'] == -1 and ':axial profile:' in s['name']}
            profile = [p for p in event['proposals']
                       if p['job'] == -1 and not p['opposite'] and p['level'] in profile_ids]
            record.update(elapsed_s=event['elapsed'], profile_peaks=len(profile_ids),
                          comparison_count=len(entry['comparisons']), reason=entry['reason'])
            ref = truth.at(entry['anchor_ns'])
            require(ref is not None, 'unscorable anchor')
            j, separation = prior.nearest(ref)
            local = prior.reference[j] @ np.linalg.inv(prior.poses[j])
            record.update(outbound_separation_m=separation, seeds=len(event['proposals']),
                          opposite=entry['opposite_seeds'])
            anchor_m, anchor_deg = c.errors(prior.reference[j], prior.transform @ prior.poses[j])
            record.update(outbound_alignment_m=anchor_m, outbound_alignment_deg=anchor_deg)
            # Scores of the raw poses concern the query anchor, never the launch time.
            for stage, source in [('seed', [p['seed'] for p in event['proposals']]),
                                  ('accepted', [p['pose'] for p in event['proposals'] if p['accepted']]),
                                  ('retained', event['candidates']),
                                  ('profile', [p['seed'] for p in profile]),
                                  ('profile_fit', [p['pose'] for p in profile if p['accepted']])]:
                poses = [c.pose(p[:3], p[3:]) @ lidar_imu for p in source]
                record[stage+'_count'] = len(poses)
                for metric, transform in [('global', prior.transform), ('local', local)]:
                    errors = [c.errors(ref, transform @ pose) for pose in poses]
                    count = sum(d <= .5 and angle <= 5. for d, angle in errors)
                    record[stage+'_'+metric] = count
                    if metric == 'global' and stage == 'seed':
                        require(count == entry['correct_seeds'], 'seed score mismatch')
                    if metric == 'global' and stage == 'retained':
                        require(count == sum(p['correct'] for p in entry['candidates']), 'retained score mismatch')
                        logged = [(p['translation_m'], p['rotation_deg']) for p in entry['candidates']]
                        require(len(logged) == len(errors) and np.allclose(logged, errors, rtol=0., atol=1.e-6),
                                'per-candidate score mismatch')
                    if errors:
                        d, a = min(errors, key=lambda x: max(x[0]/.5, x[1]/5.))
                        record[stage+'_'+metric+'_best_m'] = d
                        record[stage+'_'+metric+'_best_deg'] = a
                    if stage == 'retained' and metric == 'local' and poses:
                        # Compare both transforms for this exact pose.
                        best = errors.index((d, a))
                        gd, ga = c.errors(ref, prior.transform @ poses[best])
                        record.update(local_best_index=best, local_best_global_m=gd, local_best_global_deg=ga)
    fields = list(dict.fromkeys(k for row in records for k in row))
    writer = csv.DictWriter(output, fieldnames=fields)
    writer.writeheader()
    writer.writerows(records)


if __name__ == '__main__':
    measure(Path(sys.argv[1]).resolve(), sys.stdout)
