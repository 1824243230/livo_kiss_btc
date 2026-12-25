import contextlib
import hashlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
import replay_corridor_online as replay


MS = 1_000_000


class CloudTest(unittest.TestCase):
    def test_audits_live_scan_against_saved_mapping_points(self):
        points = np.array([[1, 2, 3], [4, 5, 6]], dtype='<f4')
        scans = [dict(frame='map', stamp=20, count=2, received=50,
                      digest=hashlib.sha256(points.tobytes()).hexdigest())]
        commits = [dict(admitted=0, stamp_ns=10), dict(admitted=1, stamp_ns=20)]
        verify = lambda: replay.check_clouds(scans, commits, points, 'map', np.array([10,20]))
        self.assertEqual(verify()['points'], 2)
        with self.assertRaises(ValueError):
            points[1,0] += .1
            verify()
        with self.assertRaises(ValueError):
            commits[0]['admitted'] = 1
            verify()


class LaunchTest(unittest.TestCase):
    def test_capture_connects_cloud_before_ready_for_effective_audit(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'valid_mask.png').touch()
            sensor = root / 'sensor.yaml'
            sensor.write_text('common: {}\n')
            args = replay.parse_args(['--bag', str(root / 'livo.bag'), '--sensor', str(sensor),
                                      '--out', str(root / 'trial'), '--arg', 'corridor_mapping:=1',
                                      '--arg', 'corridor_audit:=True'])
            ros = MagicMock()
            ros.get_param.return_value = dict(common={}, preprocess={},
                                              corridor_mapping=dict(enabled=True, audit=True))
            events = []
            def subscriber(topic, *unused, **kwargs):
                return SimpleNamespace(unregister=lambda: None,
                                       get_num_connections=lambda: events.append(topic) or 1)
            ros.Subscriber.side_effect = subscriber
            ros.set_param.side_effect = lambda key, value: events.append(key.split('_')[-1])
            modules = {name: MagicMock() for name in ['rosbag', 'nav_msgs.msg', 'sensor_msgs.msg', 'tf2_msgs.msg']}
            proc = MagicMock()
            proc.poll.return_value = None
            with patch.dict(sys.modules, dict(modules, rospy=ros)), \
                    patch.object(replay, 'preserve_logs', return_value=contextlib.nullcontext()), \
                    patch.object(replay.subprocess, 'Popen', return_value=proc), \
                    patch.object(replay.time, 'sleep'), patch.object(replay, 'deliver'):
                replay.capture(args)
            self.assertIn('/cloud_registered', events[:events.index('ready')])

    def test_launch_parameters_are_specific_to_package(self):
        base = ["--sensor", "config.yaml", "--out", "recording", "--bag", "input/livo.bag"]
        main = replay.parse_args(base + ["--package", "sa_livo", "--launch", "mapping_livo_loop.launch",
                                         "--camera", "camera.yaml", "--arg", "corridor_mapping:=true"])
        command = replay.launch_args(main, "trial")
        self.assertIn("corridor_mapping:=true", command)
        self.assertIn("loop_enabled:=false", command)
        self.assertTrue(any(arg.startswith("camera_params_file:=") for arg in command))
        other = replay.parse_args(base + ["--arg", "image_valid_mask:=custom.png"])
        command = replay.launch_args(other, "trial")
        self.assertEqual(command[:2], ["yh_livo", "mapping_long_corridor.launch"])
        self.assertEqual([arg for arg in command if arg.startswith("image_valid_mask:=")],
                         ["image_valid_mask:=custom.png"])
        self.assertFalse(any(arg.startswith(("camera_params_file:=", "loop_enabled:=")) for arg in command))


class TimingTest(unittest.TestCase):
    def test_exposes_tail_even_when_p95_passes(self):
        ready = np.arange(1, 1001) * 100 * MS
        received = ready + 32 * MS
        received[-1] += 1000 * MS
        result = replay.latency(ready, received)
        self.assertAlmostEqual(result["p95_ms"], 32)
        self.assertTrue(result["backlog"])
        self.assertFalse(result["passed"])
        with self.assertRaises(ValueError):
            replay.latency(ready, ready - 1)

    def test_lidar_and_imu_must_both_cover_image(self):
        # First scan does not reach image time. The second does.
        stamps = [100, 195, 205, 210]
        topics = [replay.LIDAR, replay.IMU, replay.CAMERA, replay.LIDAR]
        rows = [dict(topic=k, header_ns=t * MS, coverage_ns=end * MS,
                     plan_ns=(1000 + t) * MS, sent_ns=(1002 + t) * MS)
                for k, t, end in zip(topics, stamps, [200, 195, 205, 310])]
        rows.insert(3, dict(topic=replay.IMU, header_ns=207 * MS, coverage_ns=207 * MS,
                            plan_ns=1207 * MS, sent_ns=1209 * MS))
        window_hash = (195 * MS * 1099511628211 ^ (207 * MS)) & ((1 << 64) - 1)
        commits = [dict(header_ns=205 * MS, stamp_ns=205 * MS, imu_count=1, imu_hash=window_hash)]
        planned, sent = replay.ready_times(rows, commits)
        self.assertEqual(planned.tolist(), [1210 * MS])
        self.assertEqual(sent.tolist(), [1212 * MS])
        with self.assertRaises(ValueError):
            replay.ready_times(rows[:-1], commits)
        rows[-1]["plan_ns"] += 1
        with self.assertRaises(ValueError):
            replay.ready_times(rows, commits)

    def test_scan_end_uses_retained_points(self):
        points = np.zeros(10, dtype="3f4,f4,u2,f4")
        points["f0"][:, 0] = 2
        points["f3"] = np.arange(10) / 100.
        points["f0"][9, 0] = 0.5
        points["f2"][6] = 16
        msg = SimpleNamespace(data=points.tobytes(), point_step=22, is_bigendian=False)
        config = dict(blind=.6, max_range=150., scan_line=16, point_filter_num=3,
                      velodyne_time_scale=1000.)
        self.assertEqual(replay.scan_duration_ns(msg, config), 30 * MS)


class PoseTest(unittest.TestCase):
    def setUp(self):
        self.poses = []
        self.trace = [dict(kind="begin", session="trial", version=2)]
        self.stamps = np.array([1_517_157_223_402_456_936])
        self.raw = np.array([[self.stamps[0] * 1e-9, 1., 2., 3., 0., 0., 0., 1.]])
        state = dict(session="trial", state_seq=1, generation=1, base_ns=int(self.stamps[0]),
                     epoch=0, valid=True, continuous=True, pending=False)
        self.trace.append(dict(state, kind="state"))
        for i, topic in enumerate([replay.ODOM, "/tf"], 1):
            common = dict(source_ns=int(self.stamps[0]), topic=topic, digest=str(i))
            self.trace.append(dict(state, kind="publish", publication_id=i, stream_seq=1,
                                   output="estimate", **common))
            self.poses.append(dict(common, frame="camera_init", child="aft_mapped",
                                   pose=[1., 2., 3., 0., 0., 0., (-1.)**i],
                                   cov=[0.] * (36 if i == 1 else 0), received=100 + i))
        self.trace.append(dict(kind="end", session="trial", publications=2, dropped=0))

    def check(self):
        replay.check_poses(self.poses, self.trace, self.stamps, self.raw, "trial", "camera_init")

    def test_sign_equivalent_quaternions_are_valid(self):
        self.check()

    def test_covariance_must_be_symmetric_positive_semidefinite(self):
        cov = self.poses[0]['cov']
        for index in (0, 1):
            with self.subTest(index=index), self.assertRaises(ValueError):
                cov[index] = -1.
                self.check()
            cov[index] = 0.

    def test_rejects_pose_or_producer_disagreement(self):
        for target, change in [(self.poses[1], dict(frame="map")),
                               (self.poses[1], dict(digest="unknown")),
                               (self.poses[1], dict(pose=[1., 2., 3., 1., 0., 0., 0.])),
                               (self.trace[2], dict(valid=False)),
                               (self.trace[-1], dict(dropped=1))]:
            original = target.copy()
            with self.subTest(change=change), self.assertRaises(ValueError):
                target.update(change)
                self.check()
            target.update(original)
        self.raw[0, 1] += .01
        with self.assertRaises(ValueError):
            self.check()

    def test_detects_clock_offset_or_missing_output(self):
        self.raw[0, 0] += .001
        with self.assertRaises(ValueError):
            self.check()
        self.raw[0, 0] -= .001
        self.poses.pop()
        with self.assertRaises(ValueError):
            self.check()


class VerificationTest(unittest.TestCase):
    """Two commits with one admitted scan, no ROS or recorded data needed."""
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name)
        self.m = self.out / 'mapping'
        self.m.mkdir()
        self.launch = ['corridor_mapping:=1', 'corridor_audit:=True']
        self.points = np.array([[1., 2., 3.], [2., 3., 4.]], dtype='<f4')
        self.raw = self.m / 'raw_trajectory.tum'
        self.raw.write_text('0.1 0 0 0 0 0 0 1\n0.2 0 0 0 0 0 0 1\n')
        self.corrected = self.m / 'corridor_trajectory.tum'
        self.corrected.write_bytes(self.raw.read_bytes())
        self.saved = self.m / 'corridor_map.pcd'
        self.pcd(self.saved, self.points)
        self.pcd(self.m / 'corridor_raw.pcd', self.points)
        self.cloud = self.out / 'clouds.jsonl'
        self.cloud.write_text(json.dumps(dict(stamp=200*MS, received=210*MS, count=2,
                                              frame='map', digest=hashlib.sha256(self.points.tobytes()).hexdigest())))
        (self.out / 'delivery.csv').write_text('topic,header_ns,load_ns,plan_ns,sent_ns\n' +
                                              ''.join(f'{replay.CAMERA},{t},1,{t},{t+1}\n'
                                                      for t in (100*MS, 200*MS)))
        (self.m / 'observations.csv').write_text('stamp_ns,header_ns,admitted\n100000000,100000000,0\n200000000,200000000,1\n')
        (self.m / 'pose_validity.jsonl').touch()
        (self.out / 'observer.jsonl').touch()

    def pcd(self, path, points):
        header = ('FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n')
        path.write_bytes(header.encode() + points.tobytes())

    def verify(self, audit=True, enabled=True, leaf=.15, exact=False):
        replay.write_json(self.out / 'manifest.json', dict(session='trial', frame='map', launch=self.launch, exact_camera_time=exact))
        params = dict(corridor_mapping=dict(enabled=enabled, audit=audit))
        if leaf is not None:
            params['pcd_save'] = dict(filter_size_pcd=leaf)
        (self.out / 'params.yaml').write_text(json.dumps(params))
        counts = dict(camera=2, imu=0, lidar=0)
        sensors = {k: replay.audit.empty_sequence() for k in counts}
        for t in (100*MS, 200*MS):
            replay.audit.observe(sensors['camera'], t)
        camera = dict(queued=2, rate_filtered=0, queue_evictions=0)
        ready = np.array([100, 200])*MS
        stream = [dict(source_ns=int(t), received=int(t+MS), pose=[0,0,0,0,0,0,1]) for t in ready]
        with patch.multiple(replay, EXPECTED=counts, OUTPUT_FRAMES=2), \
                patch.object(replay.audit, 'read_mapper', return_value=(sensors, camera)), \
                patch.object(replay, 'check_poses', return_value={replay.ODOM: stream, '/tf': stream}), \
                patch.object(replay, 'ready_times', return_value=(ready, ready)), \
                contextlib.redirect_stdout(io.StringIO()):
            return replay.verify(self.out)

    def test_one_ns_slip_is_rejected_for_new_captures(self):
        self.assertTrue(self.verify(exact=True)['passed'])
        bad = self.raw.read_text().replace('0.1 ', '0.100000001 ')
        self.raw.write_text(bad)
        self.corrected.write_text(bad)
        with self.assertRaises(ValueError):
            self.verify(exact=True)

    def test_effective_audit_cannot_skip_cloud_verification(self):
        self.assertIn('cloud', self.verify())
        self.cloud.write_text('')
        with self.assertRaises(ValueError):
            self.verify()

    def test_default_leaf_matches_mapper_without_parameter(self):
        self.assertEqual(self.verify(leaf=None)['voxel_audit']['leaf_m'], .5)

    def test_disabled_legacy_profile_needs_no_corridor_files(self):
        self.launch = []
        self.saved.unlink()
        self.corrected.unlink()
        self.assertTrue(self.verify(audit=False, enabled=False)['passed'])

    def test_mismatched_voxel_map_is_rejected(self):
        self.launch = ['corridor_mapping:=true', 'corridor_audit:=true']
        self.pcd(self.saved, self.points + 1)
        with self.assertRaises(ValueError):
            self.verify()

    def test_non_audited_mapping_still_checks_trajectory_and_map(self):
        self.launch = ['corridor_mapping:=true']
        self.cloud.unlink()
        (self.m / 'corridor_raw.pcd').unlink()
        self.assertTrue(self.verify(False)['passed'])
        self.corrected.write_text('different\n')
        with self.assertRaises(ValueError):
            self.verify(False)
        self.corrected.write_bytes(self.raw.read_bytes())
        self.saved.unlink()
        with self.assertRaises((ValueError, FileNotFoundError)):
            self.verify(False)


if __name__ == "__main__":
    unittest.main()
