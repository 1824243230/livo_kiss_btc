import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import numpy as np


SCORER = Path(__file__).resolve().parents[3] / 'scripts/evaluate_corridor_map.py'
START = 1517157223402456999


def pcd(path, xyz):
    header = ('VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
              f'COUNT 1 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\nPOINTS {len(xyz)}\nDATA binary\n')
    path.write_bytes(header.encode() + np.column_stack((xyz, np.zeros(len(xyz)))).astype('<f4').tobytes())


class CorridorMapTests(unittest.TestCase):
    """A right-angle path on two sampling clocks with a known 90 degree change of basis."""

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.tum = self.root / 'poses.tum'
        self.gt = self.root / 'truth.csv'
        self.frames = self.root / 'local.bin'
        self.raw = self.root / 'raw.pcd'
        self.down = self.root / 'down.pcd'
        self.out = self.root / 'score.json'
        self.cmd = [sys.executable, '-B', str(SCORER), '--trajectory', str(self.tum),
                    '--reference', str(self.gt), '--map', str(self.raw),
                    '--frames', str(self.frames), '--output', str(self.out)]
        with self.gt.open('w') as stream:
            print('timestamp,p_w_b_x,p_w_b_y,p_w_b_z,q_w_b_x,q_w_b_y,q_w_b_z,q_w_b_w', file=stream)
            for i in range(-18, 1367):
                t = i * .2017
                x, y = max(0., t-201.7), min(t, 201.7)
                print(f'{START+i*201700000},{x},{y},0,0,0,0.707106781,0.707106781', file=stream)
        self.make_map()

    def make_map(self, reverse=False, scale=1.):
        points = []
        local = np.array([[1, 0, 0], [-1, 0, 0]], dtype='<f4')
        with self.tum.open('w') as track, self.frames.open('wb') as frames:
            for i in range(2756):
                stamp = START + i * 100000000
                s, ns = divmod(stamp, 10**9)
                t = .1*i
                origin = np.array([min(t, 201.7)+1, 2-max(0., t-201.7), -3.]) * scale
                q = '0 0 1 0' if reverse else '0 0 0 1'
                print(f'{s}.{ns:09d}', *origin, q, file=track)
                frames.write(struct.pack('<qI', stamp+119, 2 if i else 0))
                if i:
                    frames.write(local.tobytes())
                    points.append(origin - local if reverse else origin + local)
        self.xyz = np.vstack(points)
        pcd(self.raw, self.xyz)

    def score(self, valid=True):
        proc = subprocess.run(self.cmd, text=True, capture_output=True)
        if valid:
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return json.loads(self.out.read_text())
        self.assertNotEqual(proc.returncode, 0)
        self.assertFalse(self.out.exists())
        self.assertNotIn('Traceback', proc.stderr)
        self.assertIn('error:', proc.stderr)

    def test_one_rigid_fit_and_asymmetric_cloud_coverage(self):
        pcd(self.down, self.xyz[:1]+[0, 0, 1])
        self.cmd.extend(['--downsampled', str(self.down)])
        r = self.score()
        self.assertEqual(r['matched'], 1366)
        self.assertEqual(r['empty_frames'], 1)
        self.assertEqual(r['paired']['n'], 5510)
        self.assertLess(r['paired']['max_m'], 2e-5)
        self.assertLess(r['ate_rmse_m'], 1e-7)
        self.assertEqual(r['raw']['map_to_reference']['coverage_0.2m'], 1.)
        self.assertAlmostEqual(r['downsampled']['map_to_reference']['rmse_m'], 1., places=5)
        self.assertEqual(r['downsampled']['map_to_reference']['coverage_0.3m'], 0.)
        self.assertGreater(r['downsampled']['reference_to_map']['p95_m'], 100.)
        self.assertFalse(r['independent_ground_truth_cloud'])

    def test_voxel_audit_rejects_an_unrelated_saved_map(self):
        pcd(self.down, self.xyz[:1])
        self.cmd.extend(['--downsampled', str(self.down), '--leaf', '.15'])
        self.score(valid=False)

    def test_voxel_centroids_follow_first_seen_order(self):
        groups = {}
        for p in self.xyz.astype('<f4'):
            groups.setdefault(tuple(np.floor(p.astype(float)/.15)), []).append(p)
        pcd(self.down, [np.mean(v, axis=0, dtype=float) for v in groups.values()])
        self.cmd.extend(['--downsampled', str(self.down), '--leaf', '.15'])
        self.assertEqual(self.score()['voxel_audit']['occupied'], len(groups))

    def test_nearest_neighbors_can_hide_a_wrong_attitude(self):
        self.make_map(reverse=True)
        r = self.score()
        self.assertLess(r['ate_rmse_m'], 1e-7)
        self.assertLess(r['raw']['reference_to_map']['max_m'], 2e-5)
        self.assertAlmostEqual(r['paired']['rmse_m'], 2., places=5)
        self.assertEqual(r['paired_by_imu_range']['0-10m']['n'], 5510)
        self.assertAlmostEqual(r['paired_by_imu_range']['0-10m']['rmse_m'], 2., places=5)
        self.assertEqual(r['paired']['coverage_0.2m'], 0.)

    def test_alignment_cannot_fit_scale(self):
        self.make_map(scale=1.05)
        r = self.score()
        self.assertGreater(r['ate_rmse_m'], 2.)
        self.assertGreater(r['paired']['rmse_m'], 2.)

    def test_uncorrected_map_cannot_be_saved_by_a_separate_fit(self):
        pcd(self.raw, self.xyz+[.5, 0, 0])
        self.score(valid=False)

    def test_duplicate_missing_and_truncated_evidence_is_rejected(self):
        data = self.frames.read_bytes()
        for bad in (data[12:], data[:-1], data+data[:12], struct.pack('<qI', START, 2**32-1)+data):
            with self.subTest(size=len(bad)):
                self.frames.write_bytes(bad)
                self.score(valid=False)

    def test_reject_invalid_pcd_and_short_reference(self):
        self.xyz[1, 0] = np.nan
        pcd(self.raw, self.xyz)
        self.score(valid=False)
        self.make_map()
        self.gt.write_text('\n'.join(self.gt.read_text().splitlines()[:-1]))
        self.score(valid=False)


if __name__ == "__main__":
    unittest.main()
