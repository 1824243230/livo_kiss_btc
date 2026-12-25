"""Independent RC2 range checks, without ROS or the recording."""
import copy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from evaluate_hawkins import score
import hawkins_geometry_audit as audit


ROOT = Path(__file__).resolve().parents[1]


def corridor(reverse=False, single=False, jump=False, stop=126.):
    """One fixed plane, observed from a unit-speed flight along its normal."""
    direction = -1 if reverse else 1
    start = 150. if reverse else 95.
    times = np.arange(start - .4, stop, .1)
    rings = np.repeat([3, 5, 7], 8)
    frames = []
    for t in times:
        d = (17. + t - start if reverse else 52. - t + start)
        if jump and t > start + 15:
            d -= 2.
        points = np.column_stack([np.full(24, d * direction), np.tile(np.linspace(-1, 1, 8), 3),
                                  (rings-5)*.4])
        frames.append((t, points, np.zeros_like(rings) if single else rings))
    return frames


class GeometryAudit(unittest.TestCase):
    def setUp(self):
        self.stamps = np.arange(1385, dtype=np.int64) * 201720000
        self.elapsed = self.stamps * 1.e-9
        self.positions = np.column_stack([self.elapsed*.9, self.elapsed*0, self.elapsed*0])

    def test_heldout_geometry_audit(self):
        ref = self.stamps, self.positions, Rotation.identity(len(self.stamps))
        times = np.linspace(self.stamps[-1366], self.stamps[-1], 2756, dtype=np.int64)
        trajectory = (times, np.column_stack([times*1.e-9, times*0, times*0]),
                      Rotation.identity(len(times)))
        baseline = score(ref, trajectory)
        for leg in ('outbound', 'return'):
            frames = corridor(reverse=leg == 'return', stop=186.)
            report = audit.audit_leg(leg, self.elapsed, ref[1], frames)
            self.assertTrue(report['available'])
            self.assertTrue(report['conflict'])
            self.assertAlmostEqual(report['difference_m']['median'], -.1 * .20172 * 99)
            self.assertEqual(report['valid_pairs'], report['windows'])
            indices = [i for row in report['pairs'] for i in (row['i'], row['j'])]
            self.assertEqual(len(indices), len(set(indices)))
            self.assertGreaterEqual(min(p['min_rings'] for p in report['pairs']), 2)

        gap = [frame for frame in corridor() if abs(frame[0] - 110.) > 1.]
        for frames, kind, reason in [(corridor(single=True), 'excluded_frames', 'single_ring'),
                                     (corridor(jump=True), 'excluded_pairs', 'surface_switch'),
                                     (gap, 'excluded_pairs', 'track_gap'),
                                     (corridor(stop=115.5), 'excluded_pairs', 'coverage')]:
            with self.subTest(reason=reason):
                report = audit.audit_leg('outbound', self.elapsed, ref[1], frames)
                self.assertGreater(report[kind][reason], 0)
                self.assertEqual(sum(report['excluded_pairs'].values()) + report['valid_pairs'],
                                 report['windows'])
                self.assertEqual(sum(report['excluded_frames'].values()) + report['fitted_frames'],
                                 len(frames))
                self.assertFalse(report['available'])
                self.assertIsNone(report['conflict'])
                self.assertLess(report['valid_pairs'], 5)
        self.assertEqual(score(ref, trajectory), baseline)

    def test_five_distinct_pairs_required(self):
        # Endpoints are spaced by 0.2 s. Move the last observation through
        # the fifth window end while preserving the previous four windows.
        t = self.elapsed
        p = np.column_stack([t, t*0, t*0])
        for count in (4, 5):
            report = audit.audit_leg('outbound', t, p, corridor(stop=115.05 + .2*(count-1)))
            self.assertEqual(report['valid_pairs'], count)
            self.assertEqual(report['available'], count == 5)
            if count == 5:
                self.assertFalse(report['conflict'])

    def test_calibration_and_camera(self):
        config = yaml.safe_load((ROOT / 'src/yh_livo/config/long_corridor.yaml').read_text())
        rect = yaml.safe_load((ROOT / 'validation/hawkins_corridor/rectify.yaml').read_text())
        mask = np.full((480, 640), 255, np.uint8)
        cal = audit.check_calibration(config, rect, mask)
        np.testing.assert_allclose(cal['lever_arm_m'], [.08, .029, .03])
        # Reverse direction and use millimetres, one change at a time.
        ext = config['extrin_calib']
        for section, key, value in [
                ('extrin_calib', 'extrinsic_R', np.reshape(ext['extrinsic_R'], (3, 3)).T.ravel()),
                ('extrin_calib', 'extrinsic_T', [80., 29., 30.]),
                ('extrin_calib', 'Pcl', -np.array(ext['Pcl'])),
                ('camera', 'fx', 740.729), ('camera', 'd1', .1),
                ('preprocess', 'velodyne_time_scale', 1.),
                ('preprocess', 'point_filter_num', 2),
                ('localization', 'enabled', True), ('time_offset', 'imu_time_offset', .009)]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                tampered = copy.deepcopy(config)
                tampered[section][key] = value
                audit.check_calibration(tampered, rect, mask)
        with self.assertRaisesRegex(ValueError, 'mask'):
            audit.check_calibration(config, rect, mask*0)
        rect['mei']['D'][0] += .02
        with self.assertRaisesRegex(ValueError, 'MEI'):
            audit.check_calibration(config, rect, mask)

    def test_original_packet_clock(self):
        # Block 0 straddles azimuth wrap. Its 32 returns were omitted by
        # the decoder. The first surviving return is 110592 ns into the packet.
        raw = np.zeros((1, 12, 100), np.uint8)
        raw[0, 0, 2:4] = [155, 140]  # 35995 hundredths of a degree
        raw[:, :, 4:].reshape(1, 12, 32, 3)[:, :, :, 1] = 2
        ids = np.arange(32, 384)
        offsets = ((ids//16)*55296 + (ids%16)*2304) * 1.e-9
        ring = ids%16//2 + 8*(ids%2)
        ranges = np.full(len(ids), 1.024)
        audit.check_firings(raw, [0], offsets, ring, ranges)
        with self.assertRaisesRegex(ValueError, 'clock'):
            audit.check_firings(raw, [0], offsets*1000., ring, ranges)
        with self.assertRaisesRegex(ValueError, 'ring'):
            audit.check_firings(raw, [0], offsets, ring[::-1], ranges)
        with self.assertRaisesRegex(ValueError, 'range'):
            audit.check_firings(raw, [0], offsets, ring, ranges*2.)

    def test_holdout_before_rotation_and_filtering(self):
        # An inversion in the point clock must not change the selected phase.
        cloud = np.zeros(9, dtype='3f4,f4,u2,f4')
        cloud['f0'][:, 0] = [50., 40., 1., 50., 40., 25., 50., 40., 25.]
        cloud['f2'] = np.arange(9)
        cloud['f3'] = [0., .001, .002, .003, .004, .011, .009, .012, .015]
        points = audit.wall_returns(95., cloud)
        np.testing.assert_allclose(points[:, 0], [95.011, 95.015])
        cal = dict(lever_arm_m=[.1, .2, .3], rotation_IL=np.eye(3))
        rotation = lambda t: Rotation.from_euler('z', (t-95.)*10.)
        frames = list(audit.wall_frames('outbound', points, cal, rotation))
        self.assertEqual(len(frames), 1)
        time, projected, rings = frames[0]
        self.assertAlmostEqual(time, 95.013)
        np.testing.assert_array_equal(rings, [5, 8])
        expected = Rotation.from_euler('z', [.11, .15]).apply([25.1, .2, .3])
        np.testing.assert_allclose(projected, expected, atol=1.e-6)

    def test_rectifier_boundary_retains_original_stamp(self):
        # The rectifier's floating point 10 Hz slot rolls over 256 ns before
        # an integer boundary in this recording. No header is retimestamped.
        stamps = [1517157442818513872, 1517157442859265840, 1517157442899999744]

        data = bytes(640*480*3)

        def records(topics):
            for stamp in stamps:
                clock = SimpleNamespace(to_nsec=lambda: stamp)
                image = SimpleNamespace(header=SimpleNamespace(stamp=clock), data=data,
                                        width=640, height=480, encoding='bgr8', step=1920)
                yield '/camera_1/image_raw', image, clock

        kept = {}
        rect = yaml.safe_load((ROOT / 'validation/hawkins_corridor/rectify.yaml').read_text())
        list(audit._scans(SimpleNamespace(read_messages=records), rect, [], kept))
        self.assertEqual(list(kept), [stamps[0], stamps[2]])

    def test_rectified_pixels_match_fixed_point_interpolation(self):
        rect = yaml.safe_load((ROOT / 'validation/hawkins_corridor/rectify.yaml').read_text())
        x, y = audit.rectification_map(rect)
        raw = np.arange(480*640*3, dtype=np.uint8).reshape(480, 640, 3)
        i, dx = np.divmod(np.rint(32*x).astype(np.int32), 32)
        j, dy = np.divmod(np.rint(32*y).astype(np.int32), 32)
        dx, dy = dx[..., None], dy[..., None]
        top = raw[j, i]*(32-dx) + raw[j, i+1]*dx
        bottom = raw[j+1, i]*(32-dx) + raw[j+1, i+1]*dx
        result = ((top*(32-dy) + bottom*dy + 512)//1024).astype(np.uint8)
        def stream(data, rectify):
            def records(topics):
                for i in (1, 2, 3):
                    clock = SimpleNamespace(to_nsec=lambda: i*100000000)
                    image = SimpleNamespace(header=SimpleNamespace(stamp=clock), data=data,
                                            width=640, height=480, encoding='bgr8', step=1920)
                    yield topics[1], image, clock

            images = {}
            list(audit._scans(SimpleNamespace(read_messages=records), rectify, [], images))
            return images

        source = stream(raw.tobytes(), rect)
        target = stream(result.tobytes(), None)
        audit._verify_images(source, target)
        target[200000000] = 'tampered'
        with self.assertRaisesRegex(ValueError, 'pixel'):
            audit._verify_images(source, target)
        del target[200000000]
        with self.assertRaisesRegex(ValueError, 'clock'):
            audit._verify_images(source, target)

    def test_all_group_intersection(self):
        scans = {1517157219088119030: 10, 1517157219188119030: 8}
        inputs = dict(bag='a'*64, mask='b'*64, config='c'*64)
        with tempfile.TemporaryDirectory() as d:
            runs = Path(d)
            frozen = {'preprocess': {'point_filter_num': 3},
                      'localization': {'enabled': False}, 'camera': {'fx': 295.}}
            settings = {'/laserMapping/preprocess/point_filter_num': 3,
                        '/laserMapping/localization/enabled': False, '/laserMapping/camera/fx': 295.}

            def seal(directory):
                hashes = {p.name: audit.sha(p) for p in directory.iterdir() if p.name != 'sealed.json'}
                (directory / 'sealed.json').write_text(json.dumps(hashes))

            for group in ('B0', 'B', 'S', 'G', 'V', 'I', 'J'):
                for k in (1, 2):
                    trial = runs / f'{group}-{k}'
                    trial.mkdir()
                    (trial / 'manifest.json').write_text(json.dumps(dict(group=group, inputs=inputs)))
                    (trial / 'params.yaml').write_text(yaml.safe_dump(settings))
                    if group not in ('B0', 'B'):
                        (trial / 'recovery_sources.csv').write_text(
                            'scan_ns,index,role\n1517157219088119030,7,plane\n')
                    seal(trial)
            result = audit.audit_sources(scans, runs, inputs, frozen)
            self.assertEqual(len(result['trials']), 14)
            self.assertEqual(result['reserved'], 5)
            csv = runs / 'J-2/recovery_sources.csv'
            for stamp, idx, error in [(1517157219088119030, 2, 'leak'),
                                      (1517157219088119031, 1, 'scan'),
                                      (1517157219188119030, 9, 'index')]:
                with self.subTest(error=error), self.assertRaisesRegex(ValueError, error):
                    csv.write_text(f'scan_ns,index,role\n{stamp},{idx},other\n')
                    seal(csv.parent)
                    audit.audit_sources(scans, runs, inputs, frozen)
            csv.write_text('scan_ns,index,role\n1517157219188119030,1,plane\n')
            with self.assertRaisesRegex(ValueError, 'sealed'):
                audit.audit_sources(scans, runs, inputs, frozen)
            seal(csv.parent)
            settings['/laserMapping/preprocess/point_filter_num'] = 2
            (runs / 'B-1/params.yaml').write_text(yaml.safe_dump(settings))
            seal(runs / 'B-1')
            with self.assertRaisesRegex(ValueError, 'point_filter_num'):
                audit.audit_sources(scans, runs, inputs, frozen)
            (runs / 'B0-1/manifest.json').write_text(
                json.dumps(dict(group='B0', inputs=dict(inputs, bag='d'*64))))
            seal(runs / 'B0-1')
            with self.assertRaisesRegex(ValueError, 'bag'):
                audit.audit_sources(scans, runs, inputs, frozen)


if __name__ == '__main__':
    unittest.main()
