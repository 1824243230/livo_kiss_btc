#!/usr/bin/python3
"""Run without ROS or bags using /usr/bin/python3 -B scripts/test_benchmark_batch_frontend.py."""
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import benchmark_batch_frontend as bench


class BatchBenchmarkTest(unittest.TestCase):
    def test_all_experiment_files_are_accepted(self):
        overlays = list((bench.CONFIG / 'batch').glob('*.yaml'))
        self.assertTrue(overlays)
        for overlay in overlays:
            with self.subTest(overlay=overlay):
                self.assertEqual(bench.profile(overlay)['saif'], bench.profile(None)['saif'])

    def test_merge_keeps_robust_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'candidate.yaml'
            path.write_text('lio:\n  dynamic_parallel_en: true\n')
            config = bench.profile(path)
            self.assertTrue(config['lio']['dynamic_parallel_en'])
            self.assertTrue(config['lio']['ordered_neighbors_en'])
            self.assertGreater(config['saif']['scan_recovery_min_gate'], 0)
            path.write_text('common:\n  img_topic: /other\n')
            with self.assertRaises(ValueError):
                bench.profile(path)
            path.write_text('lio:\n  dynamic_paralell_en: true\n')
            with self.assertRaisesRegex(ValueError, 'dynamic_paralell_en'):
                bench.profile(path)
            path.write_text('lio:\n  parallel_min_points: 0.5\n')
            with self.assertRaisesRegex(ValueError, 'parallel_min_points'):
                bench.profile(path)

    def test_only_performance_changes_must_reproduce_the_control(self):
        a = dict(mode='profile', trajectory_sha256='a', observations_sha256='b')
        b = dict(a, mode='optimized')
        c = dict(a, mode='midpoint', trajectory_sha256='c')
        configs = [dict(batch_profile_en=True), dict(compact_support_en=True), dict(imu_midpoint_en=True)]
        bench.verify_equivalence([a, b, c], configs)
        for field in ('trajectory_sha256', 'observations_sha256'):
            with self.assertRaisesRegex(ValueError, field):
                bench.verify_equivalence([a, dict(b, **{field: 'changed'}), c], configs)
        # An estimator variant can be first, or the only requested run.
        bench.verify_equivalence([c, b], configs[::-1][:2])

    def test_invalid_ranges_are_rejected_before_replay(self):
        for settings in [dict(parallel_min_points=1025), dict(parallel_full_points=10),
                         dict(batch_max_ms=.1), dict(batch_weak_weight=1.1)]:
            with self.assertRaises(ValueError):
                bench.check_options(settings)

    def test_dump_matches_saved_profile(self):
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            config = bench.profile(None)
            config['lio'].update(batch_profile_en=True, imu_midpoint_en=True)
            (directory / 'profile.yaml').write_text(yaml.safe_dump(config))
            dumped = {f'/laserMapping/{group}/{key}': value for group, fields in config.items()
                      for key, value in fields.items()}
            self.assertTrue(bench.verify_profile(directory, dumped)['imu_midpoint_en'])
            dumped['/laserMapping/lio/imu_midpoint_en'] = False
            with self.assertRaisesRegex(ValueError, 'imu_midpoint_en'):
                bench.verify_profile(directory, dumped)

    def test_measured_profiles_require_every_point_count_in_order(self):
        options = dict(batch_profile_en=True, dynamic_parallel_en=True, query_cache_en=True,
                       sparse_plane_en=True, adaptive_batches_en=True, batch_weak_weight=.75,
                       batch_cauchy_en=True)
        log = ''.join(f'roslaunch: [ SA-BATCH ] points={n} workers={w} association_ms={w}.000000 '
                      f'hits=13 sparse=4 windows=5 weak=2 weighted=7 target_ms=5.0000 cauchy={s:.4f}\n'
                      for n, w, s in [(100, 1, 0), (150, 2, 2), (1050, 4, 1.5)])
        points = [100, 150, 1050]
        stats = bench.batch_stats(log, points, options)
        self.assertEqual([stats[f'workers_{i}'] for i in (1, 2, 3, 4)], [1, 1, 0, 1])
        self.assertEqual(stats['profile_frames'], 3)
        self.assertEqual(stats['cache_hits'], 39)
        self.assertEqual(stats['sparse_matches'], 12)
        self.assertEqual(stats['batch_windows'], 15)
        self.assertEqual(stats['weak_windows'], 6)
        self.assertEqual(stats['weighted_points'], 21)
        self.assertEqual(stats['cauchy_frames'], 2)
        self.assertAlmostEqual(stats['association_mean_ms'], 7 / 3)
        self.assertAlmostEqual(stats['association_p95_ms'], 3.8)
        self.assertAlmostEqual(stats['association_p99_ms'], 3.96)
        self.assertEqual(bench.batch_stats('', points, {}), {'profile_frames': 0})
        for bad, expected in [('', points), (log + log, points), (log, points[::-1]),
                              (log.replace('weak=2', 'weak=6'), points),
                              (log.replace('workers=2', 'workers=4'), points),
                              (log.replace('cauchy=2.0000', 'cauchy=2.0e9'), points),
                              (log.replace('1.000000', 'nan'), points)]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                bench.batch_stats(bad, expected, options)
        with self.assertRaises(ValueError):
            bench.batch_stats(log, points, dict(options, query_cache_en=False))

    def test_valid_rows_and_input_checks(self):
        stamp = 1_000_000_000
        obs = dict(stamp_ns=str(stamp), header_ns='990000000', imu_count='4', imu_hash='77',
                   point_count='20', point_hash='22', admitted='1', solved='1', rank='4',
                   plane_supports='8', observable_rank='6')
        quality = dict(timestamp='1', finite='1', map_blocked='0', frontend_ms='1.25', points='11')
        expected = hashlib.sha256(b'1000000000,990000000,20,22,4,77\n').hexdigest()
        accepted, elapsed, points = bench.validate_rows([stamp], [obs], [quality], expected)
        self.assertEqual(points, [11])
        np.testing.assert_array_equal(accepted, [True])
        np.testing.assert_array_equal(elapsed, [1.25])
        for bad in ([], [dict(obs, stamp_ns='900000000')], [dict(obs, point_hash='23')],
                    [dict(obs, imu_hash='88')], [dict(obs, plane_supports='4')]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                bench.validate_rows([stamp], bad, [quality], expected)
        for bad in ([], [dict(quality, frontend_ms='nan')], [dict(quality, timestamp='0.9')],
                    [dict(quality, map_blocked='1')]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                bench.validate_rows([stamp], [obs], bad, expected)

    def test_hilti_frozen_intervals_include_tail_without_truth(self):
        period = 100_000_000
        times = np.arange(8) * period
        poses = np.repeat(np.eye(4)[None, :, :], len(times), axis=0)
        truth = bench.c.Trajectory(times[:6], poses[:6].copy())
        poses[3:, 0, 3] = 10.
        track = bench.c.Trajectory(times, poses)
        with tempfile.TemporaryDirectory() as folder:
            ref = Path(folder) / 'pauses.csv'
            ref.write_text('first_blocked_ns,last_blocked_ns,slices,elapsed_ms\n'
                           '100000000,200000000,2,200\n300000000,400000000,2,200\n'
                           '500000000,500000000,1,100\n600000000,700000000,2,200\n')
            stats = bench.fixed_pauses(track, np.ones(len(times), dtype=bool), truth, ref)
        self.assertEqual(stats['fixed_pause_admitted'], 6)
        self.assertEqual(stats['fixed_pause_pairs'], 2)
        self.assertEqual(stats['fixed_pause_rmse_pos_cm'], 0.)


if __name__ == '__main__':
    unittest.main()
