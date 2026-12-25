"""Check effective RC2 parameters without requiring a bag or a running master."""
from pathlib import Path
import subprocess
import tempfile
import unittest

import numpy as np
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]


def parameters(*args):
    launch = PACKAGE / 'launch/mapping_long_corridor.launch'
    dump = subprocess.check_output(['roslaunch', '--dump-params', str(launch), *args])
    return {key.split('/', 2)[2]: value for key, value in yaml.safe_load(dump).items()
            if key.startswith('/laserMapping/')}


class LongCorridorTest(unittest.TestCase):
    def test_integrated_mapping_is_opt_in(self):
        self.assertFalse(parameters().get('corridor_mapping/enabled', False))
        p = parameters('corridor_mapping:=true', 'corridor_audit:=true')
        self.assertTrue(p.get('corridor_mapping/enabled'))
        self.assertTrue(p.get('corridor_mapping/audit'))
        self.assertEqual(p['gyro_heading/corridor_tau_s'], 11.)
        self.assertEqual(p['lio/grazing_noise_m'], .015)
        self.assertFalse(p['uav/imu_rate_odom'])

    def test_spatial_correction(self):
        self.assertEqual(parameters().get('gyro_heading/corridor_tau_s', 0.), 0.)
        args = ['corridor_tau_s:=7']
        p = parameters(*args)
        self.assertEqual(p['gyro_heading/corridor_tau_s'], 7.)
        self.assertEqual(p['gyro_heading/inertial_tau_s'], 4.)
        for mode in ('rc2_lio:=true', 'lio_only:=true'):
            self.assertEqual(parameters(mode, *args)['gyro_heading/corridor_tau_s'], 0.)

    def test_frontend_defaults(self):
        p = parameters()
        self.assertTrue(p.get('saif/observability_en'))
        self.assertTrue(p.get('saif/bootstrap_overlap_en'))
        self.assertTrue(p.get('gyro_heading/enabled'))
        self.assertEqual(p['gyro_heading/inertial_tau_s'], 4.)
        for value in (0, 5):
            override = parameters('inertial_tau_s:=' + str(value))
            self.assertEqual(override['gyro_heading/inertial_tau_s'], value)
            self.assertTrue(override['gyro_heading/enabled'])
        self.assertEqual(p['preprocess/blind'], 0.6)
        self.assertFalse(p.get('sa_vio/plane_patch_warp_en', False))
        self.assertEqual(p.get('time_offset/imu_time_offset', 0.), 0.)
        self.assertTrue(p.get('sa_vio/local_quality_en'))
        self.assertTrue(p.get('sa_vio/patch_information_en'))
        self.assertEqual(p['lio/min_plane_spread_ratio'], 0.05)
        self.assertAlmostEqual(p['lio/grazing_noise_m'], 0.0025)
        self.assertEqual(parameters('grazing_noise_m:=0')['lio/grazing_noise_m'], 0.)
        self.assertEqual(p['sa_vio/info_scale'], 1.5)
        self.assertFalse(p.get('common/zupt_en', False))
        legacy = parameters('lio_only:=true')
        self.assertFalse(legacy.get('saif/observability_en', False))
        self.assertFalse(legacy.get('saif/bootstrap_overlap_en', False))
        self.assertFalse(legacy.get('gyro_heading/enabled', False))
        self.assertEqual(legacy['preprocess/blind'], 2.)
        self.assertEqual(legacy.get('lio/min_plane_spread_ratio', 0.), 0.)
        # A caller supplying a separate LIO profile still owns its settings.
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml') as f:
            yaml.safe_dump({'saif': {'observability_en': True, 'bootstrap_overlap_en': True},
                            'preprocess': {'blind': 1.2}}, f)
            f.flush()
            custom = parameters('lio_only:=true', 'params_file:=' + f.name)
            self.assertTrue(custom['saif/observability_en'])
            self.assertTrue(custom['saif/bootstrap_overlap_en'])
            self.assertEqual(custom['preprocess/blind'], 1.2)

    def test_rc2_lio(self):
        p = parameters('rc2_lio:=true')
        self.assertEqual(parameters('rc2_lio:=true', 'lio_only:=false')['common/img_en'], 0)
        self.assertEqual(p['common/img_en'], 0)
        self.assertEqual(p['common/imu_topic'], '/imu/data')
        self.assertEqual(p['common/image_valid_mask'], '')
        self.assertTrue(p['saif/observability_en'])
        self.assertTrue(p['saif/bootstrap_overlap_en'])
        self.assertFalse(p['gyro_heading/enabled'])
        self.assertEqual(p['gyro_heading/inertial_tau_s'], 0.)
        self.assertAlmostEqual(p['lio/grazing_noise_m'], .015)
        self.assertEqual(p['preprocess/blind'], .6)
        legacy = parameters('lio_only:=true')
        self.assertEqual(legacy.get('lio/grazing_noise_m', 0.), 0.)
        off = parameters('rc2_lio:=true', 'grazing_noise_m:=0')
        self.assertEqual(off['lio/grazing_noise_m'], 0.)
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml') as f:
            yaml.safe_dump({'lio': {'grazing_noise_m': .002},
                            'common': {'imu_topic': '/my_imu'}}, f)
            f.flush()
            custom = parameters('rc2_lio:=true', 'params_file:=' + f.name)
            self.assertAlmostEqual(custom['lio/grazing_noise_m'], .002)
            self.assertEqual(custom['common/imu_topic'], '/my_imu')
            self.assertEqual(custom['common/img_en'], 0)

    def test_rectified_bag(self):
        p = parameters('direct_bag_path:=/tmp/rc2/livo.bag')
        self.assertEqual(p['common/imu_topic'], '/imu/data')
        self.assertEqual(p['common/img_en'], 1)
        self.assertEqual(p['common/img_topic'], '/camera_1/image_rect')
        self.assertFalse(p['common/img_compressed_en'])
        self.assertEqual(p['common/img_rate_hz'], 0.0)  # Already sampled by rectify_mei_bag.
        self.assertEqual(p['common/image_valid_mask'], '/tmp/rc2/valid_mask.png')
        self.assertEqual(p['common/lid_topic'], '/velodyne_points')
        self.assertEqual([p['preprocess/' + k] for k in ('lidar_type', 'scan_line', 'scan_rate')],
                         [2, 16, 10])
        self.assertEqual([p['imu/' + k] for k in ('imu_en', 'imu_int_frame', 'gravity_norm',
                                                 'acc_cov', 'gyr_cov', 'b_acc_cov', 'b_gyr_cov')],
                         [True, 30, 9.7946, 0.1, 0.1, 0.0001, 0.0001])
        self.assertEqual(p['localization/calibration_id'], 'hawkins_vlp16_mei')

    def test_external_streams_and_legacy_lio(self):
        p = parameters('image_valid_mask:=/tmp/rc2/custom.png')
        self.assertEqual(p['common/image_valid_mask'], '/tmp/rc2/custom.png')
        self.assertEqual(p['common/imu_topic'], '/imu/data')
        for extra, topic in [([], '/handsfree/imu'), (['imu_topic:=/imu/data'], '/imu/data')]:
            p = parameters('lio_only:=true', 'direct_bag_path:=/tmp/decoded.bag', *extra)
            self.assertEqual(p['common/img_en'], 0)
            self.assertEqual(p['common/imu_topic'], topic)
            self.assertFalse(p.get('common/image_valid_mask'))

    def test_mei_and_extrinsics(self):
        p = parameters()
        profile = yaml.safe_load((PACKAGE / 'config/long_corridor_livo_profile.yaml').read_text())
        rect = yaml.safe_load((ROOT / profile['rectification']).read_text())
        self.assertEqual(profile['lidar_topic'], '/velodyne_packets')
        self.assertEqual(rect['lidar_topic'], p['common/lid_topic'])
        self.assertEqual(rect['imu_topic'], p['common/imu_topic'])
        self.assertEqual(rect['image_topic'], '/camera_1/image_raw')
        self.assertEqual(rect['image_rate_hz'], 10.0)
        self.assertEqual(rect['imu_acc_scale'], 1.0)
        self.assertEqual(p['camera/model'], 'Pinhole')
        self.assertEqual([p['camera/' + k] for k in ('width', 'height')], [640, 480])
        self.assertEqual([p[f'camera/d{i}'] for i in range(4)], [0.0] * 4)
        fx, fy, cx, cy = [p['camera/' + k] for k in ('fx', 'fy', 'cx', 'cy')]
        intrinsic = np.array(rect['mei']['K']).reshape(3, 3)
        intrinsic[0, 0] /= 1 + rect['mei']['xi'][0]
        intrinsic[1, 1] /= 1 + rect['mei']['xi'][0]
        expected = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]
        np.testing.assert_allclose(intrinsic.ravel(), expected, atol=1e-10, rtol=0)
        self.assertEqual(rect['virtual_camera']['K'], expected)

        def transform(name):
            t = np.array(p[f'calibration_reference/{name}/data']).reshape(4, 4)
            u, _, vt = np.linalg.svd(t[:3, :3])
            t[:3, :3] = u @ vt
            return t

        il = transform('laser_to_imu')
        cl = np.linalg.solve(transform('rgb_camera_to_imu'), il)
        for t, rotation, translation in [(il, 'extrinsic_R', 'extrinsic_T'), (cl, 'Rcl', 'Pcl')]:
            np.testing.assert_allclose(p['extrin_calib/' + rotation], t[:3, :3].ravel(), atol=1e-10, rtol=0)
            np.testing.assert_allclose(p['extrin_calib/' + translation], t[:3, 3], atol=1e-10, rtol=0)


if __name__ == '__main__':
    unittest.main()
