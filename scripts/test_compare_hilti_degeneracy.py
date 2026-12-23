#!/usr/bin/python3
"""Run with /usr/bin/python3 -B scripts/test_compare_hilti_degeneracy.py."""
import os
import shutil
import subprocess
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare_hilti_degeneracy as compare
import evaluate_hilti_frontend as frontend
import ncd_common as c


class DegeneracyTest(unittest.TestCase):
    def test_reference_window_uses_elapsed_time_and_excludes_last_insertion(self):
        stamps = np.array([0, 1, 2, 3, 10, 11, 12])
        mask = [True, False, False, True, False, True, False]
        self.assertEqual(compare.longest_pause(stamps, mask), slice(4, 5))
        self.assertEqual(compare.longest_pause(stamps, [False] * 7), slice(0, 7))
        self.assertIsNone(compare.longest_pause(stamps, [True] * 7))

    def test_no_truth_in_pause(self):
        self.assertEqual(compare.format_rmse(np.empty((0, 2))), 'no GT')

    def test_all_pauses_keep_terminal_dropout_and_separate_origins(self):
        stamps = np.arange(11) * 100_000_000
        admitted = [True, False, False, True, False, True, False, False, True, False, False]
        spans, masks = compare.pause_coverage(stamps, admitted, stamps[:9])
        self.assertEqual(spans, [slice(1, 3), slice(6, 8), slice(9, 11)])
        self.assertEqual([np.flatnonzero(m).tolist() for m in masks], [[1, 2], [6, 7]])
        # A different global offset in each interval introduces no local drift.
        poses = np.tile(np.eye(4), (9, 1, 1))
        gt = c.Trajectory(stamps[:9], poses.copy())
        poses[5:, 0, 3] = 8.
        track = c.Trajectory(stamps[:9], poses)
        for mask in masks:
            np.testing.assert_allclose(compare.relative_errors(track, gt, mask), [[0., 0.]])

    def test_bad_gate_diagnostics_are_rejected(self):
        for gate in ('nan', '-0.1', '1.1'):
            with self.assertRaisesRegex(ValueError, 'gate weight'):
                compare.support_summary([dict(gate0=gate, plane_supports='6', admitted='1')])

    def test_visual_quality_thresholds_and_missing_recovery_messages(self):
        rows = [dict(gate0=.5, plane_supports=6, admitted='1', visual_q=q)
                for q in (0, .049, .05, 1)]
        compare.mark_recoveries(rows, 'legacy replay')
        summary = compare.support_summary(rows)
        self.assertIn('q=0 (1) q>=0.05 (2)', summary)
        self.assertNotIn('SA-RECOVERY', summary)
        for q in ('nan', '-0.1', '1.1'):
            with self.assertRaisesRegex(ValueError, 'visual quality'):
                compare.support_summary([dict(rows[0], visual_q=q)])

    def test_recovery_messages_match_only_individual_admitted_slices(self):
        rows = [dict(stamp_ns=t, gate0=.5, plane_supports=6, admitted='1', visual_q=.1)
                for t in (c.NS, 2*c.NS + 417)]
        entry = '[ SA-RECOVERY ] scan=7 time=2.000000 supports=6\n'
        compare.mark_recoveries(rows, entry)
        self.assertIn('SA-RECOVERY=1', compare.support_summary(rows))
        self.assertIn('SA-RECOVERY=0', compare.support_summary(rows[:1]))
        for invalid in (rows, rows[:1], [dict(rows[1], admitted='0', recovered=False)]):
            with self.assertRaisesRegex(ValueError, 'unmatched or duplicate'):
                compare.mark_recoveries(invalid, entry)
        with self.assertRaisesRegex(ValueError, 'incomplete'):
            compare.mark_recoveries(rows, '[ SA-RECOVERY ] scan=7')

    def test_all_runs_use_the_same_pause_and_input_digest(self):
        poses = np.repeat(np.eye(4)[None, :, :], 766, axis=0)
        poses[:, 0, 3] = np.arange(766)
        poses[:, 1, 3] = np.arange(766) % 2
        track = c.Trajectory(123*c.NS + np.arange(766) * (c.NS // 10), poses)
        params = '/laserMapping/saif/observability_en: true\n/laserMapping/saif/force_lio_only_en: false'

        def audit(directory, track, *, on_observation):
            blocked = (3, 4) if directory.name == 'base' else (1, 2, 3)
            for i, t in enumerate(track.times):
                on_observation(dict(stamp_ns=t, admitted='0' if i in blocked else '1',
                                    reason='no_support' if i in blocked else 'accepted',
                                    visual_q=0 if i == 490 else .04 if i == 610 else .05,
                                    gate0=0 if i in blocked else .5, plane_supports=0 if i in blocked else 10))
            init = 900 if directory.name == 'other' else 30
            return init, len(track.times)-len(blocked), (1, 2), 0, 0, 0

        runs = [Path('base'), Path('new')]
        with patch.object(c, 'read_tum', return_value=track), patch.object(Path, 'read_text', return_value=params), \
                patch.object(frontend, 'audit', side_effect=audit) as check:
            lines = compare.compare(runs, track).splitlines()
            self.assertEqual(check.call_count, 2)
            self.assertIn('GT samples=2', lines[1])
            self.assertIn('GT samples=120', lines[2])
            slow = [line for line in lines if line.startswith('  slow ')]
            self.assertEqual(len(slow), 2)
            for line in slow:
                self.assertIn('admitted=120/120', line)
                self.assertIn('q=0 (1) q>=0.05 (119)', line)
            self.assertIn('admitted=1/2 median_supports=5 gate0<0.05=1 blocked=1 no_support=1', lines[-1])
            with self.assertRaisesRegex(ValueError, 'input slices'):
                compare.compare([runs[0], Path('other')], track)

    @unittest.skipUnless(shutil.which('roslaunch'), 'ROS is needed for parameter dumps')
    def test_recovery_profile_respects_lio_mode_and_explicit_profiles(self):
        src = Path(__file__).resolve().parents[1] / 'src'
        env = dict(os.environ, ROS_PACKAGE_PATH=f"{src}:{os.environ.get('ROS_PACKAGE_PATH', '')}")

        def params(*args):
            cmd = ['roslaunch', '--dump-params', 'yh_livo', 'hilti_exp18.launch',
                   'output_dir:=/tmp/hilti-parameter-dump', *args]
            return yaml.safe_load(subprocess.check_output(cmd, env=env))

        custom = f"frontend_profile_file:={src}/yh_livo/config/hilti_exp18_visual.yaml"
        self.assertEqual(params(), params('lio_only:=true'))
        for extra in ([], ['enhanced:=true'], ['super_lio:=true'], [custom]):
            with self.subTest(extra=extra):
                self.assertEqual(params('lio_only:=true', *extra),
                                 params('lio_only:=true', 'robust_livo:=true', *extra))
        joint = params('robust_livo:=true')
        self.assertFalse(joint['/laserMapping/saif/force_lio_only_en'])
        self.assertTrue(joint['/laserMapping/saif/observability_en'])
        self.assertGreater(joint['/laserMapping/saif/scan_recovery_min_gate'], 0)
        self.assertGreater(joint['/laserMapping/sa_vio/reference_age_s'], 0)
        self.assertTrue(joint['/laserMapping/sa_vio/adaptive_noise_en'])
        overlay = src / 'yh_livo/config/batch/optimized.yaml'
        optimized = params('robust_livo:=true', f'batch_profile_file:={overlay}')
        expected = dict(joint)
        for key, value in yaml.safe_load(overlay.read_text())['lio'].items():
            expected[f'/laserMapping/lio/{key}'] = value
        self.assertEqual(optimized, expected)
        self.assertFalse(params('super_lio:=true')['/laserMapping/sa_vio/adaptive_noise_en'])
        self.assertFalse(params('robust_livo:=true', custom)['/laserMapping/saif/observability_en'])

    def test_global_alignment_matches_frontend_and_keeps_local_offset(self):
        times = np.arange(8) * (c.NS // 10)
        poses = np.repeat(np.eye(4)[None, :, :], 8, axis=0)
        poses[:, :2, 3] = np.tile([[0, 0], [1, 0], [1, 1], [0, 1]], (2, 1))
        gt = c.Trajectory(times, poses)
        estimate = poses.copy()
        estimate[4:, 2, 3] = .2
        track = c.Trajectory(times, estimate)
        errors = frontend.aligned_errors(track, gt)
        np.testing.assert_allclose(frontend.score(track, gt), [.1, 0.], atol=1e-10)
        # Fitting each half independently would hide the 20 cm displacement.
        np.testing.assert_allclose(errors[:, 0], .1)
        self.assertEqual(compare.format_rmse(errors[4:]), '10.0000 cm / 0.0000 deg')
        # The late offset cancels for motion measured entirely after the jump.
        np.testing.assert_allclose(compare.relative_errors(track, gt, times >= times[4]), 0.)
        across = compare.relative_errors(track, gt, (times >= times[3]) & (times <= times[4]))
        np.testing.assert_allclose(across, [[.2, 0.]])
        self.assertFalse(len(compare.relative_errors(track, gt, times == times[0])))

    def test_rotation_errors_are_in_degrees(self):
        times = np.arange(3) * (c.NS // 10)
        poses = np.repeat(np.eye(4)[None, :, :], 3, axis=0)
        poses[1, 0, 3] = poses[2, 1, 3] = 1
        estimate = poses.copy()
        estimate[:, :2, :2] = [[0., -1.], [1., 0.]]
        np.testing.assert_allclose(frontend.score(c.Trajectory(times, estimate), c.Trajectory(times, poses)),
                                   [0., 90.], atol=1e-10)

    def test_gap_and_truncated_tracks_are_rejected(self):
        poses = np.repeat(np.eye(4)[None, :, :], 6, axis=0)
        times = np.arange(6) * (c.NS // 10)
        gt = c.Trajectory(times, poses)
        for ids in ([0, 1, 4, 5], [1, 2, 3, 4, 5], [0, 1, 2, 3, 4]):
            with self.assertRaisesRegex(ValueError, 'incomplete trajectory'):
                frontend.aligned_errors(c.Trajectory(times[ids], poses[ids]), gt)


if __name__ == '__main__':
    unittest.main()
