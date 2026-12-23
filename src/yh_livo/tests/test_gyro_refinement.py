"""Synthetic gravity-aligned motion for the offline gyro heading estimator."""
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'offline'))
from refine_gyro_heading import refine_heading


def trajectory(rate=0., drift=0., revisit=False):
    # 10 Hz poses, with 200 Hz IMU extending beyond both endpoints.
    t = np.arange(601) / 10.
    ti = np.arange(-20, 12021) / 200.
    yaw = rate * t + drift * np.sin(2 * np.pi * t / t[-1])
    if revisit:
        # Almost two laps, with nonidentical radii to avoid tied neighbors.
        phase = .217 * t
        radius = 12. + .006 * t
        x, y = radius * np.cos(phase), radius * np.sin(phase)
    else:
        x, y = 2 * t, np.sin(.1 * t)
    raw = np.column_stack((t, x + 3, y - 5, .1 * np.sin(t),
                           Rotation.from_euler('z', yaw).as_quat()))
    imu = np.zeros((len(ti), 7))
    imu[:, 0], imu[:, 3], imu[:, 6] = ti, rate, 9.81
    return raw, imu


def step_lengths(poses):
    return np.linalg.norm(np.diff(poses[:, 1:4], axis=0), axis=1)


class GyroRefinementTest(unittest.TestCase):
    def assert_poses_close(self, actual, expected, tolerance=1e-8):
        np.testing.assert_array_equal(actual[:, 0], expected[:, 0])
        np.testing.assert_allclose(actual[:, 1:4], expected[:, 1:4], atol=tolerance, rtol=0)
        # Compare rotations directly since antipodal quaternions are equivalent.
        delta = Rotation.from_quat(actual[:, 4:]) * Rotation.from_quat(expected[:, 4:]).inv()
        self.assertLess(np.linalg.norm(delta.as_rotvec(), axis=1).max(), tolerance)

    def test_constant_rate_through_yaw_wrap(self):
        raw, imu = trajectory(rate=.29, revisit=True)
        for mode in ('constant', 'revisit'):
            with self.subTest(mode=mode):
                self.assert_poses_close(refine_heading(raw.copy(), imu.copy(), mode=mode), raw)

    def test_zero_gyro_removes_slow_drift_and_no_revisit_falls_back(self):
        raw, imu = trajectory(drift=.10)
        constant = refine_heading(raw.copy(), imu.copy(), mode='constant')
        result = refine_heading(raw.copy(), imu.copy(), mode='revisit')
        self.assert_poses_close(result, constant)
        rotvec = Rotation.from_quat(result[:, 4:]).as_rotvec()
        self.assertLess(np.linalg.norm(rotvec, axis=1).max(), .04)
        self.assertGreater(np.max(np.linalg.norm(result[:, 1:4] - raw[:, 1:4], axis=1)), .5)

    def test_revisit_preserves_increments_and_rotates_with_world(self):
        raw, imu = trajectory(rate=.217, drift=.04, revisit=True)
        result = refine_heading(raw.copy(), imu.copy())
        np.testing.assert_array_equal(result[:, 0], raw[:, 0])
        np.testing.assert_allclose(result[0, 1:4], raw[0, 1:4], atol=1e-12, rtol=0)
        np.testing.assert_allclose(step_lengths(result), step_lengths(raw), atol=1e-10, rtol=0)
        np.testing.assert_allclose(np.linalg.norm(result[:, 4:], axis=1), 1., atol=1e-10, rtol=0)
        world = Rotation.from_euler('z', 1.123)

        def rotate(poses):
            return np.column_stack((poses[:, 0], world.apply(poses[:, 1:4]),
                                    (world * Rotation.from_quat(poses[:, 4:])).as_quat()))
        self.assert_poses_close(refine_heading(rotate(raw), imu), rotate(result), 1e-5)

    def test_rejects_missing_support_and_bad_samples(self):
        raw, imu = trajectory()
        for label, poses, measurements in (
                ('missing start', raw, imu[60:]),
                ('missing end', raw, imu[:-60]),
                ('pose gap', np.delete(raw, [20, 21], axis=0), imu),
                ('IMU gap', raw, np.delete(imu, np.arange(60, 68), axis=0))):
            with self.subTest(label=label), self.assertRaises(ValueError):
                refine_heading(poses, measurements)
        for column, value in ((0, 'duplicate'), (1, np.nan)):
            for index in (0, 1):
                data = [raw.copy(), imu.copy()]
                stream = data[index]
                stream[10, column] = stream[9, 0] if column == 0 else value
                with self.subTest(column=column, index=index), self.assertRaises(ValueError):
                    refine_heading(*data)


if __name__ == '__main__':
    unittest.main()
