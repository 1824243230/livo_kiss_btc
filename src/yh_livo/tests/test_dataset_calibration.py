"""Resolve ROS parameters and compare them with the calibration shipped with each bag."""
from pathlib import Path
import re
import subprocess
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

DATA = Path(__file__).resolve().parents[3] / 'dataset'


def launch(name, *args):
    raw = subprocess.check_output(['roslaunch', '--dump-params', 'yh_livo', name + '.launch', *args])
    return {k.split('/', 2)[2]: v for k, v in yaml.safe_load(raw).items()
            if k.startswith('/laserMapping/')}


def pose(sensor):
    extrinsic = sensor['extrinsics']
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(extrinsic['quaternion']).as_matrix()
    result[:3, 3] = extrinsic['translation']
    return result


class DatasetCalibrationTest(unittest.TestCase):
    def check_camera(self, p, size, intrinsics, distortion, shift):
        self.assertEqual(p['camera/model'], 'EquidistantCamera')
        self.assertEqual([p['camera/width'], p['camera/height']], size)
        self.assertEqual([p['camera/' + k] for k in ('fx', 'fy', 'cx', 'cy')], intrinsics)
        self.assertEqual([p[f'camera/k{i}'] for i in range(1, 5)], distortion)
        self.assertAlmostEqual(p['time_offset/img_time_offset'], shift, places=12)

    def check_transform(self, p, imu_lidar, camera_imu):
        for t, r, v in [(imu_lidar, 'extrinsic_R', 'extrinsic_T'), (camera_imu @ imu_lidar, 'Rcl', 'Pcl')]:
            np.testing.assert_allclose(p['extrin_calib/' + r], t[:3, :3].ravel(), rtol=0, atol=1e-9)
            np.testing.assert_allclose(p['extrin_calib/' + v], t[:3, 3], rtol=0, atol=1e-9)

    def test_launch_profiles(self):
        for name, args, lidar, kind, lines, image in [
            ('hilti_uzh', [], '/os_cloud_node/points', 3, 64, '/alphasense/cam0/image_raw'),
            ('hilti_uzh', ['livox:=true'], '/livox/lidar', 1, 1, '/alphasense/cam0/image_raw'),
            ('hilti_exp07', [], '/hesai/pandar', 5, 32, '/alphasense/cam0/image_raw'),
            ('hilti_exp07', ['camera:=cam2'], '/hesai/pandar', 5, 32, '/alphasense/cam2/image_raw'),
            ('hilti_exp18', ['robust_livo:=true'], '/hesai/pandar', 5, 32, '/alphasense/cam0/image_raw'),
            ('ncd', [], '/os_cloud_node/points', 3, 128, '/alphasense_driver_ros/cam3/compressed'),
        ]:
            with self.subTest(name=name, args=args):
                p = launch(name, *args)
                self.assertEqual(p['common/lid_topic'], lidar)
                self.assertEqual(p['common/img_topic'], image)
                self.assertEqual(p['common/img_compressed_en'], name == 'ncd')
                self.assertEqual(p['common/imu_topic'], '/alphasense_driver_ros/imu' if name == 'ncd'
                                 else '/alphasense/imu')
                self.assertEqual([p['preprocess/' + k] for k in ('lidar_type', 'scan_line', 'scan_rate')],
                                 [kind, lines, 10])

    def test_uzh_frames(self):
        source = DATA / 'Hilti-2021/UZH_Tracking_Area_Run_2/calibration.yaml'
        if not source.is_file():
            self.skipTest('No local UZH calibration')
        sensors = yaml.safe_load(source.read_text())['sensors']
        cam = sensors['cam0']['intrinsics']['parameters']
        for args, il in [([], pose(sensors['os_lidar']) @ pose(sensors['os_sensor'])),
                         (['livox:=true'], pose(sensors['livox_frame']))]:
            p = launch('hilti_uzh', *args)
            self.check_camera(p, cam['image_size'], [cam[k] for k in ('fx', 'fy', 'cx', 'cy')],
                              [cam[f'k{i}'] for i in range(1, 5)], 0.0)
            self.check_transform(p, il, np.linalg.inv(pose(sensors['cam0'])))

    def test_phasma25(self):
        folders = [DATA / 'Hilti-2022', DATA / 'Hilti-2021_exp18_corridor_lower_gallery_2']
        if not any(path.is_dir() for path in folders):
            self.skipTest('No local Phasma25 calibration')
        for path, name, args in [(folders[0], 'hilti_exp07', []), (folders[0], 'hilti_exp07', ['camera:=cam2']),
                                 (folders[1], 'hilti_exp18', [])]:
            if not path.is_dir():
                continue
            p = launch(name, *args)
            files = [yaml.safe_load(f.read_text()) for f in path.glob('*.yaml')]
            sensors, = (doc['sensors'] for doc in files if 'sensors' in doc)
            cam, = (c for doc in files for key, c in doc.items()
                    if key.startswith('cam') and c['rostopic'] == p['common/img_topic'])
            self.check_camera(p, cam['resolution'], cam['intrinsics'], cam['distortion_coeffs'],
                              cam['timeshift_cam_imu'])
            self.check_transform(p, pose(sensors['PandarXT-32']), np.array(cam['T_cam_imu']))

    def test_quad_cam3(self):
        reports = list(DATA.glob('2021-07-01-*quad-*/*-cam3-results-imucam.txt'))
        if not reports:
            self.skipTest('No local Quad cam3 calibration')
        p = launch('ncd')
        for path in reports:
            text = path.read_text()
            def values(label):
                return yaml.safe_load(text.split(label + ': ', 1)[1].splitlines()[0])
            shift = float(text.split('timeshift cam0 to imu0:')[1].splitlines()[1])
            self.check_camera(p, [720, 540], values('Focal length') + values('Principal point'),
                              values('Distortion coefficients'), shift)
            block = text.split('T_ci:', 1)[1].split('T_ic:', 1)[0].split('[[', 1)[1]
            ci = np.fromstring(re.sub(r'[\[\]]', '', block), sep=' ').reshape(4, 4)
            il = np.diag([1., -1., -1., 1.])
            il[:3, 3] = [-0.037, -0.008, -0.026]
            self.check_transform(p, il, ci)


if __name__ == '__main__':
    unittest.main()
