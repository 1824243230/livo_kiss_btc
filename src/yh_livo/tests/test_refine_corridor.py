"""Regression tests for the completed-run spatial pose smoother."""
import sys
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'offline'))
import refine_corridor as rc


class CorridorTest(unittest.TestCase):
    def setUp(self):
        self.raw = np.zeros((301, 7))
        self.raw[:, 0] = np.arange(len(self.raw))*.2 + 14.
        self.raw[:, -1] = 1.

    def test_identity_and_stationary(self):
        for speed in (1., 0.):
            self.raw[:, 0] *= speed
            np.testing.assert_allclose(rc.refine(self.raw, self.raw, self.raw, 4.), self.raw)

    def test_constant_rotation_uses_transport(self):
        gyro = self.raw.copy()
        yaw = Rotation.from_euler('z', .05)
        gyro[:, 3:] = yaw.as_quat()
        gyro[:, :3] = yaw.apply(self.raw[:, :3]-self.raw[0, :3])+self.raw[0, :3]
        np.testing.assert_allclose(rc.refine(self.raw, gyro, gyro, 4.), gyro, atol=1e-9, rtol=0.)

    def test_revisited_places_share_only_the_correction(self):
        p = np.array([[0., 0., 0.], [10., 0., 0.], [0., 0., 0.]])
        d = np.array([[1., 0., 0.], [2., 0., 0.], [-1., 0., 0.]])
        np.testing.assert_allclose(rc.smooth_field(p, d, 1.), [[0, 0, 0], [2, 0, 0], [0, 0, 0]])
        d[:] = [.5, 1., -2.]
        np.testing.assert_allclose(rc.smooth_field(p, d, 8.), d)

    def test_opposite_errors_on_return(self):
        raw = np.vstack((self.raw, self.raw[::-1]))
        estimate = raw.copy()
        estimate[1:301, 0] -= .5
        estimate[301:-1, 0] += .5
        np.testing.assert_allclose(rc.refine(raw, raw, estimate, 2.), raw, atol=1e-10)

    def test_reject_bad_measurements(self):
        for field, value in [(0, np.nan), (6, 0.)]:
            est = self.raw.copy()
            est[1, field] = value
            with self.assertRaises(ValueError):
                rc.refine(self.raw, self.raw, est, 4.)
        for width in (0., np.inf):
            with self.assertRaises(ValueError):
                rc.refine(self.raw, self.raw, self.raw, width)

    def test_reject_wrong_run(self):
        gyro = self.raw.copy()
        gyro[:, 0] *= -1.
        with self.assertRaises(ValueError):
            rc.refine(self.raw, gyro, self.raw, 4.)
        gyro[:, 3:] = Rotation.from_euler('z', .1).as_quat()
        with self.assertRaises(ValueError):
            rc.refine(self.raw, self.raw, gyro, 4.)

    def test_preserve_timestamps_refuse_overwrite_and_wrong_clock(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            labels = [f'1800000000.{i}00000001' for i in range(3)]
            for name in ('raw', 'gyro', 'corridor'):
                path = folder/(name+'_trajectory.tum')
                path.write_text(''.join(f'{s} 0 0 0 0 0 0 1\n' for s in labels))
            rc.run(folder)
            rows = (folder/'offline_trajectory.tum').read_text().splitlines()
            self.assertEqual([line.split()[0] for line in rows], labels)
            with self.assertRaises(FileExistsError):
                rc.run(folder)
            path.write_text(path.read_text().replace(labels[0], '1800000000.000000002'))
            with self.assertRaises(ValueError):
                rc.run(folder)


if __name__ == '__main__':
    unittest.main()
