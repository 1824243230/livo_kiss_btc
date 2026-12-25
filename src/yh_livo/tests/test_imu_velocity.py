"""Sensor-only regression tests for velocity refinement."""
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'offline'))
from imu_velocity import refine_velocity


class ImuVelocityTest(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(201) * .1
        self.raw = np.zeros((len(self.t), 8))
        self.raw[:, 0] = self.t
        self.raw[:, 7] = 1.
        self.imu = np.zeros((4001, 7))
        self.imu[:, 0] = np.arange(len(self.imu)) * .005
        self.imu[:, 6] = 9.81
        self.states = np.zeros((len(self.t), 16))
        self.states[:, 0] = self.t + 100.  # mat_out uses a different epoch

    def solve(self, heading=None, norm=9.81):
        self.states[:, 4:7] = self.raw[:, 1:4]
        return refine_velocity(self.raw, self.raw if heading is None else heading,
                               self.imu, self.states, 9.81, norm)

    def test_static(self):
        np.testing.assert_allclose(self.solve(), 0., atol=1.e-8)

    def test_constant_velocity(self):
        self.states[:, 7] = 1.2
        self.raw[:, 1] = 1.2 * self.t + 100.
        np.testing.assert_allclose(self.solve(), self.raw[:, 1:4], atol=1.e-8, rtol=0.)

    def test_rotation_bias_and_acceleration(self):
        # Constant world acceleration while the IMU rotates around its y axis.
        self.states[:, 7] = .25 * self.t
        self.raw[:, 1] = .125 * self.t**2
        self.raw[:, 4:] = Rotation.from_euler('y', .4 * self.t).as_quat()
        self.states[:, 11] = .001
        self.states[:, 14] = .003
        self.imu[:, 2] = .401
        axes = Rotation.from_euler('y', .4 * self.imu[:, 0])
        force = axes.inv().apply([.25, 0., 9.81]) + [0., .003, 0.]
        self.imu[:, 4:] = force * (9.79 / 9.81)
        np.testing.assert_allclose(self.solve(norm=9.79), self.raw[:, 1:4], atol=1.e-8, rtol=0.)

    def test_heading_frame(self):
        self.raw[:, 1] = self.t + .2 * np.cos(self.t)
        self.raw[:, 2] = .02 * np.sin(2 * self.t)
        self.imu[:, 4] = -.19 * np.cos(self.imu[:, 0])
        adjusted = self.solve()
        self.assertGreater(np.max(abs(adjusted - self.raw[:, 1:4])), .001)
        heading = self.raw.copy()
        rotation = Rotation.from_rotvec([.1, -.25, 1.])
        offset = np.array([12., -1., 100.])
        heading[:, 1:4] = rotation.apply(heading[:, 1:4]) + offset
        heading[:, 4:] = rotation.as_quat()
        np.testing.assert_allclose(self.solve(heading), rotation.apply(adjusted) + offset,
                                   atol=1.e-8, rtol=0.)

    def test_velocity_smoothing_reduces_supported_jitter(self):
        self.states[:, 7] = 1.
        self.raw[:, 1] = self.t + .01 * np.sin(5. * self.t)
        corrected = self.solve()
        self.assertLess(np.std(np.diff(corrected[:, 0])), .1 * np.std(np.diff(self.raw[:, 1])))
        np.testing.assert_allclose(corrected[[0, -1]], self.raw[[0, -1], 1:4], atol=1.e-8)

    def test_imu_clock(self):
        for imu in (self.imu[1:], self.imu[:-1], self.imu[::-1],
                    np.delete(self.imu, np.arange(400, 410), axis=0)):
            with self.assertRaises(ValueError):
                refine_velocity(self.raw, self.raw, imu, self.states, 9.81, 9.81)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            self.solve(norm=0.)
        with self.assertRaises(ValueError):
            self.solve(heading=self.raw[1:])
        for samples, column, invalid in [(self.imu, 3, np.nan), (self.imu, 0, 0.),
                                         (self.states, 4, 1.), (self.raw, 7, .01)]:
            old = samples[1, column]
            samples[1, column] = invalid
            with self.assertRaises(ValueError):
                refine_velocity(self.raw, self.raw, self.imu, self.states, 9.81, 9.81)
            samples[1, column] = old


if __name__ == '__main__':
    unittest.main()
