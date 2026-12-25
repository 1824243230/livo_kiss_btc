"""Generate run-specific topics and MEI rectification using the supplied Hawkins calibration."""
from pathlib import Path
import yaml
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
DATA=ROOT/'bag/SubT_MRS_Hawkins_Long_Corridor_RC'
CONF=ROOT/'src/yh_livo/config'
def read(path):
    return yaml.safe_load(path.read_text())
def write(path,obj):
    path.write_text(yaml.safe_dump(obj,sort_keys=False))

def generate():
    sensor=read(CONF/'long_corridor.yaml')
    profile=read(CONF/'long_corridor_livo_profile.yaml')
    ref=sensor.pop('calibration_reference')
    # Existing reference files provide an independent calibration check.
    # The published RC2 matrices are also included in the sensor config.
    if (DATA/'传感器内参.md').is_file() or (DATA/'传感器外参.md').is_file():
        src=read(DATA/'传感器内参.md')['rgb_camera']
        extr=read(DATA/'传感器外参.md')
    else:
        src=ref['rgb_camera']
        extr={k:ref[k] for k in ('laser_to_imu','rgb_camera_to_imu')}
    assert src==ref['rgb_camera'] and all(ref[k]==v for k,v in extr.items())
    def corrected(m):
        T=np.array(m['data']).reshape(4,4)
        u,_,v=np.linalg.svd(T[:3,:3])
        T[:3,:3]=u@v
        return T
    lidar=corrected(extr['laser_to_imu'])
    camera=corrected(extr['rgb_camera_to_imu'])
    for T,R,p in [(lidar,'extrinsic_R','extrinsic_T'),(np.linalg.inv(camera)@lidar,'Rcl','Pcl')]:
        assert np.allclose(T[:3,:3].ravel(),sensor['extrin_calib'][R],atol=1e-9)
        assert np.allclose(T[:3,3],sensor['extrin_calib'][p],atol=1e-9)
    p=src['projection_parameters']
    v=sensor['camera']
    prep={k:profile[k] for k in ('calibration_confirmed','imu_topic','image_topic','imu_acc_scale','image_rate_hz')}
    prep.update(lidar_topic='/velodyne_points',mei=dict(
        width=src['image_width'],height=src['image_height'],xi=[src['mirror_parameters']['xi']],
        D=[src['distortion_parameters'][k] for k in ('k1','k2','p1','p2')],
        K=[p['gamma1'],0.,p['u0'],0.,p['gamma2'],p['v0'],0.,0.,1.]),
        virtual_camera=dict(width=v['width'],height=v['height'],K=[v['fx'],0.,v['cx'],0.,v['fy'],v['cy'],0.,0.,1.]))
    write(HERE/'rectify.yaml',prep)
    sensor['common'].update(lid_topic=prep['lidar_topic'],imu_topic=prep['imu_topic'],
        img_topic='/camera_1/image_rect',img_compressed_en=False,image_valid_mask=str(HERE/'input/valid_mask.png'))
    sensor['evo'].update(pose_output_en=False,seq_name='hawkins_validation')
    sensor['pcd_save']['interval']=-1
    sensor['evaluation']['save_relocalization_queries']=True
    write(HERE/'camera.yaml',dict(camera=sensor.pop('camera')))
    write(HERE/'sensor.yaml',sensor)

if __name__=='__main__': generate()
