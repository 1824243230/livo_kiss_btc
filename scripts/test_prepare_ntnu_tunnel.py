"""Offline regression checks for the NTNU flight. No ROS master required."""
import hashlib
import json
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

import prepare_ntnu_tunnel as tunnel


ROOT = Path(__file__).resolve().parents[1]
REF = ROOT / "docs/experiments/ntnu-tunnel"
DATA = ROOT / "dataset/shuju"


class TunnelTest(unittest.TestCase):
    def test_sync_rollover(self):
        # Actual first and last columns of complete frame 97 span two triggers.
        raw = [55013370256, 55099900000, 56000100000, 56013168728]
        pulses = np.array([1693536404240165920, 1693536404340165920])
        stamps = tunnel.column_times(raw, pulses)
        self.assertEqual(stamps[0], 1693536404253536176)
        self.assertEqual(stamps[2] - stamps[1], 200000)
        self.assertEqual(stamps[-1] - stamps[0], 99798472)
        with self.assertRaises(ValueError):
            tunnel.column_times(raw, pulses[:1])
        with self.assertRaises(ValueError):
            tunnel.column_times([54013370256, 55013168728], pulses)

    def test_config_matches_cad(self):
        ref = yaml.safe_load((REF / "calibration.yaml").read_text())
        cfg = yaml.safe_load((ROOT / "src/yh_livo/config/ntnu_tunnel.yaml").read_text())
        self.assertEqual(ref["bag_sha256"], tunnel.SHA256)
        self.assertEqual(cfg["common"]["lid_topic"], tunnel.CLOUD)
        self.assertEqual(cfg["common"]["imu_topic"], tunnel.IMU)
        self.assertEqual(cfg["common"]["img_en"], 0)
        for name in ("T_vectornav_os_sensor", "T_vectornav_radar"):
            cad = ref["extrinsics"][name]
            rotation = Rotation.from_quat(cad["q_xyzw"]).as_matrix()
            np.testing.assert_allclose(cad["R"], rotation, atol=1e-12)
        sensor = ref["extrinsics"]["T_vectornav_os_sensor"]
        np.testing.assert_allclose(cfg["extrin_calib"]["extrinsic_R"], np.ravel(sensor["R"]))
        np.testing.assert_allclose(cfg["extrin_calib"]["extrinsic_T"], sensor["t_m"])
        gt = yaml.safe_load((REF / "ground_truth/status.yaml").read_text())
        self.assertEqual(gt["bag_sha256"], tunnel.SHA256)
        self.assertFalse(gt["available"])
        self.assertIsNone(gt["trajectory"])

    @unittest.skipUnless((DATA / "ouster_metadata.json").exists(), "no extracted metadata")
    def test_factory_calibration(self):
        raw = (DATA / "ouster_metadata.json").read_bytes()
        meta = json.loads(raw)
        ref = yaml.safe_load((REF / "calibration.yaml").read_text())
        self.assertEqual(hashlib.sha256(raw).hexdigest(), ref["sources"]["factory_sha256"])
        self.assertEqual(meta["sensor_info"]["prod_sn"], ref["lidar"]["serial"])
        for angle in ("beam_altitude_angles", "beam_azimuth_angles"):
            self.assertEqual(len(meta["beam_intrinsics"][angle]), 128)
        for name in ("imu", "lidar"):
            mat = np.reshape(meta[name + "_intrinsics"][name + "_to_sensor_transform"], (4, 4))
            expected = ref["extrinsics"]["T_os_sensor_os_" + name]
            np.testing.assert_allclose(mat[:3, :3], expected["R"])
            np.testing.assert_allclose(mat[:3, 3] * 0.001, expected["t_m"])

    @unittest.skipUnless((DATA / "tunnel_lio.bag").exists(), "no decoded bag")
    def test_decoded_bag(self):
        with tunnel.rosbag.Bag(str(DATA / "tunnel_lio.bag")) as bag:
            for topic, count in ((tunnel.CLOUD, 3241), (tunnel.IMU, 64848), (tunnel.RADAR, 3242)):
                self.assertEqual(bag.get_message_count(topic_filters=[topic]), count)
            _, msg, stamp = next(bag.read_messages(topics=[tunnel.CLOUD]))
            self.assertEqual(msg.header.frame_id, "os_sensor")
            self.assertEqual(stamp.to_nsec(), 1693536404253536176)
            self.assertEqual(msg.header.stamp, stamp)
            points = np.frombuffer(msg.data, dtype=tunnel.POINT)
            self.assertEqual(len(points), 39727)
            self.assertEqual(points["range"][0], 7189)
            np.testing.assert_allclose([points[f][0] for f in "xyz"],
                                       [-5.02724469, 0.95111250, 5.07671468], atol=1e-6)
            self.assertTrue(np.all(points["t"][1:] >= points["t"][:-1]))
            self.assertLessEqual(points["t"][-1], 100000000)


if __name__ == "__main__":
    unittest.main()
