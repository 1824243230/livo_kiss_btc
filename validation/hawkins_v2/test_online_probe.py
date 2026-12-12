"""Unit tests for replay accounting, with no ROS master or reference poses."""
import copy
import unittest
from pathlib import Path

import yaml
from online_probe import CAMERA, IMU, LIDAR, ODOM, NS, summarize, validate_sensor

FRAME = NS // 10
BASE = 1517157219000000000


def sample(n, delay_ms, dropped=()):
    events = []
    for i in range(n+2):
        at = 5*NS + i*FRAME
        stamp = BASE+i*FRAME
        for topic in (IMU, LIDAR, CAMERA):
            events.append((topic, stamp, at))
        if 0 < i <= n and i not in dropped:
            # Conversion through a double may shift the mapper stamp by ns.
            events.append((ODOM, stamp+117, at+delay_ms(i)*1000000))
    return sorted(events, key=lambda e: e[2]), dict(
        counts={t:n+2 for t in [IMU, LIDAR, CAMERA]},
        latest_imu_ns=BASE+(n+1)*FRAME, latest_point_ns=BASE+n*FRAME)


class OnlineProbe(unittest.TestCase):
    def test_init_and_tail_are_excluded_but_missing_outputs_are_not(self):
        events, audit = sample(5, lambda i:i*10, dropped=(1, 3, 5))
        result = summarize(events, audit, BASE)
        self.assertEqual(result['expected_frames'], 5)
        self.assertEqual(result['dropped_frames'], 3)
        self.assertEqual(result['published_frames'], 2)
        self.assertEqual(result['initial_wait_s'], .22)
        self.assertEqual(result['p50_ms'], 30)
        self.assertEqual(result['p95_ms'], 39)
        self.assertAlmostEqual(result['p99_ms'], 39.8)
        self.assertEqual(result['peak_backlog_frames'], 2)

    def test_stable_and_overloaded(self):
        for growing in [False, True]:
            events, audit = sample(100, lambda i:20+(20*i if growing else 0))
            result = summarize(events, audit, BASE)
            self.assertEqual(result['sustained_growth'], growing)
            self.assertEqual(result['dropped_frames'], 0)
            self.assertEqual(result['peak_backlog_frames'] > 1, growing)
            self.assertEqual(result['p95_ms'] < 100, not growing)

    def test_bad_observations_do_not_certify_latency(self):
        events, audit = sample(5, lambda i:20)
        output = next(e for e in events if e[0] == ODOM)
        for corrupted in (events[1:], events+[output],
                          [(t, s+100000 if t == ODOM else s, m) for t,s,m in events],
                          [(t, s, m-FRAME if t == ODOM else m) for t,s,m in events],
                          [e for e in events if e[0] != ODOM]):
            with self.assertRaises(ValueError):
                summarize(corrupted, audit, BASE)

    def test_only_experimental_switches_can_change(self):
        base = yaml.safe_load(Path(__file__).with_name('sensor.yaml').read_text())
        sensor = copy.deepcopy(base)
        sensor['saif']['observability_en'] = True
        sensor['sa_vio'] = dict(local_quality_en=True)
        sensor['evaluation']['record_observations'] = True
        validate_sensor(sensor)
        for field, value in [('direct_bag_path', 'full.bag'), ('image_valid_mask', 'other.png')]:
            bad = copy.deepcopy(sensor)
            bad['common'][field] = value
            with self.assertRaises(ValueError):
                validate_sensor(bad)


if __name__ == '__main__':
    unittest.main()
