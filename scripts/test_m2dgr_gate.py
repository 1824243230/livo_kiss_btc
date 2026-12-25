#!/usr/bin/env python3
"""Frame, timing and evaluation checks. No rosbag or roscore required."""
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
import rospy
from sensor_msgs.msg import PointCloud2, PointField

from evaluate_m2dgr_gate import RIG, match_times, score, xsens_poses
from prepare_m2dgr_gate import rebase_scan


ROOT = Path(__file__).resolve().parents[1]


class GateTest(unittest.TestCase):
    def test_rebase_preserves_measurement_times_and_ring(self):
        points = np.array([(0, -0.092), (12, -0.0995), (31, 0.00064)],
                          dtype=[("ring", "<u2"), ("time", "<f4")])
        msg = PointCloud2(height=1, width=3, fields=[PointField("time", 2, PointField.FLOAT32, 1)],
                          point_step=6, row_step=18, data=points.tobytes())
        msg.header.stamp = rospy.Time(1627729514, 7000)
        old_stamp = msg.header.stamp.to_nsec()
        n, size, shift, _ = rebase_scan(msg)
        result = np.frombuffer(msg.data, points.dtype)
        self.assertEqual((n, size), (2, 3))
        self.assertEqual(result["time"].min(), 0.)
        self.assertEqual(msg.header.stamp.to_nsec() - old_stamp, shift)
        np.testing.assert_array_equal(points["ring"], result["ring"])
        error = (result["time"].astype(float) - points["time"]) * 1e9 + shift
        self.assertLess(np.abs(error).max(), 5)

    def test_estimator_calibration(self):
        cfg = yaml.safe_load((ROOT / "src/yh_livo/config/m2dgr_gate.yaml").read_text())
        rig = yaml.safe_load(RIG.read_text())
        for sensor, r, t in (("imu", "extrinsic_R", "extrinsic_T"), ("camera", "Rcl", "Pcl")):
            T = np.linalg.inv(rig[sensor]["T_L_S"])
            np.testing.assert_allclose(cfg["extrin_calib"][r], T[:3, :3].ravel())
            np.testing.assert_allclose(cfg["extrin_calib"][t], T[:3, 3])
        c, k = cfg["camera"], rig["camera"]["K"]
        self.assertEqual([c[x] for x in ("fx", "fy", "cx", "cy")], [k[0][0], k[1][1], k[0][2], k[1][2]])
        self.assertEqual([c[f"d{i}"] for i in range(4)], rig["camera"]["distortion_k1_k2_p1_p2"])
        for key, density in zip(("acc_cov", "gyr_cov", "b_acc_cov", "b_gyr_cov"),
                                ("acc_n", "gyr_n", "acc_w", "gyr_w")):
            self.assertAlmostEqual(cfg["imu"][key], rig["imu"][density]**2 * 150, places=14)

    def test_lever_rotates_with_body(self):
        rig = yaml.safe_load(RIG.read_text())
        a = np.zeros((2, 8))
        a[:, 4:] = Rotation.from_euler("z", [0, 90], degrees=True).as_quat()
        p = xsens_poses(a, rig)[:, 1:4]
        np.testing.assert_allclose(p, [[.43160, .00014, .01130], [-.00014, .43160, .01130]])

    def test_association_and_no_scale_fit(self):
        idx, _ = match_times(np.array([0., .01, .02, .03]), np.array([.004, .019, .029]))
        np.testing.assert_array_equal(idx, [0, 2, 3])
        with self.assertRaises(ValueError):
            match_times(np.array([0., .01, .02]), np.array([.08]))
        p = np.array([[0., 0., 0.], [0., 1., 0.], [2., 0., 0.], [2., 1., .1]])
        ref = Rotation.from_euler("xyz", [.2, .1, -.5]).apply(p) + [-2.8e6, 4.6e6, 3.2e6]
        self.assertLess(score(ref, p)[0]["rmse_m"], 1e-8)
        self.assertGreater(score(ref, 2*p)[0]["rmse_m"], 1.)


if __name__ == "__main__":
    unittest.main()
