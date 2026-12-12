"""Post hoc scores for controls, after freezing the primary map and executable."""
import csv
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parents[1] / 'hawkins_v2'))
import run_refined as run
import score_degenerate as score


def main(path):
    run.check_seal(path / 'mapping')
    run.require(run.read(path / 'plan.json') == run.plan(), 'profile or solver changed')
    primary = run.checked_map(path)
    controls = ['all', 'noGroup', 'noVariance', 'noGroup_noVariance',
                'noGroup_noVariance_joint', 'noCross', 'balanced', 'bundle']
    rows = []
    for name in controls:
        root = here / 'variants' / name
        run.check_seal(root)
        run.require(run.read(root / 'control.json')['normal_switch'] == name, 'wrong control')
        rows.append((name, root, run.base.read_mapping(root, 'C5')))
    rows.append(('primary', path, primary))
    truth = score.Reference(score.REFERENCE)
    expected = list(map(int, score.c.read_tum(run.base.B_RAW).times))
    gyro = score.read_gyro(run.base.HERE / 'input/outbound.bag')
    writer = csv.writer(sys.stdout)
    writer.writerow(['profile', 'trajectory_sha256', 'reference_sha256', 'holdout_support',
                     'holdout_rmse_m', 'cross_window_2', 'rmse_m', 'p95_m', 'p95_deg',
                     'endpoint_m', 'endpoint_deg', 'rpe30_m', 'rpe30_deg'])
    for name, root, doc in rows:
        run.require(doc['input_sha256'] == primary['input_sha256'] and
                    doc['holdout']['sha256'] == primary['holdout']['sha256'] and
                    doc['holdout']['training_overlap'] == 0, 'unpaired inputs')
        p = root / 'mapping/C5/mapping/optimized_trajectory.tum'
        scored = score.score_mapping(p, truth, expected, gyro)
        run.require(scored['times'] == expected, 'trajectory timestamps')
        fit, rpe = scored['fit'], scored['rpe_s']['30']
        writer.writerow([name, run.digest(p), run.digest(score.REFERENCE),
                         doc['holdout']['covered'], doc['holdout']['rmse_m'],
                         doc['iterations'][1]['cross_window_accepted'],
                         fit['translation_m']['rmse'], fit['translation_m']['p95'],
                         fit['rotation_deg']['p95'], *fit['endpoint_relative_error_m_deg'],
                         rpe['translation_m']['rmse'], rpe['rotation_deg']['rmse']])


if __name__ == '__main__':
    main(Path(sys.argv[1]).resolve())
