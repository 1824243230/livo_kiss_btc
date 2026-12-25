from pathlib import Path
import os, sys, subprocess, yaml
from time import time
H=Path(__file__).resolve().parent
R=H.parents[1]
src=H.parent/'hawkins_v2'
tests={
 "fixed_gyro": {"imu":{"gyr_cov":1e-5,"b_gyr_cov":1e-10,"ba_bg_est_en":False,"acc_cov":0.01}},
 "gyro_noise":{"imu":{"gyr_cov":1e-5,"b_gyr_cov":1e-10,"acc_cov":0.01}},
 "dense_gyro":{"imu":{"gyr_cov":1e-5,"b_gyr_cov":1e-10,"ba_bg_est_en":False,"acc_cov":0.01},"preprocess":{"point_filter_num":1,"filter_size_surf":0.25}},
 "longrange":{"preprocess":{"filter_size_surf":0.35,"point_filter_num":1,"blind":3.0},"lio":{"adaptive_support_en":False,"chi2_thres":9.0,"voxel_size":1.0,"max_layer":1,"beam_err":0.03,"dept_err":0.03},"saif":{"baseline_lio_association_en":True}},
 "downweight":{"lio":{"near_range_extra_m":0.1,"near_range_scale_m":4.0,"beam_err":0.02}},
 "far":{"preprocess":{"blind":3.0},"lio":{"beam_err":0.01,"dept_err":0.03}},
 'quiet': {'imu':{'gyr_cov':0.001,'b_gyr_cov':1e-6,'acc_cov':0.02,'b_acc_cov':1e-5}},
 'dense': {'preprocess':{'filter_size_surf':0.2,'point_filter_num':1}},
 'direct':{'lio':{'adaptive_support_en':False,'chi2_thres':25.},'saif':{'baseline_lio_association_en':True}},
 'visoff':{'sa_vio':{'info_scale':0.}},
 'dense_direct':{'preprocess':{'filter_size_surf':0.25,'point_filter_num':1},'lio':{'adaptive_support_en':False,'chi2_thres':25.},'saif':{'baseline_lio_association_en':True}},
 'direct1':{'preprocess':{'filter_size_surf':0.25,'point_filter_num':1},'lio':{'adaptive_support_en':False,'chi2_thres':25.,'voxel_size':1.},'saif':{'baseline_lio_association_en':True}},
 'dense_quiet':{'preprocess':{'filter_size_surf':0.25,'point_filter_num':1},'imu':{'gyr_cov':0.001,'b_gyr_cov':1e-6,'acc_cov':0.02,'b_acc_cov':1e-5}},
 'std':{'preprocess':{'filter_size_surf':0.25,'point_filter_num':1},'lio':{'adaptive_support_en':False,'chi2_thres':25.,'voxel_size':0.5},'saif':{'baseline_lio_association_en':True},'imu':{'gyr_cov':0.01,'acc_cov':0.5}},
}
for name in sys.argv[1:]:
 cfg=yaml.safe_load((src/'sensor.yaml').read_text())
 for key,params in tests[name].items():cfg.setdefault(key,{}).update(params)
 folder=H/name; folder.mkdir(exist_ok=True)
 if not (folder/'raw_trajectory.tum').exists():
  (folder/'sensor.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False))
  args=[sys.executable,str(R/'src/yh_livo/tests/run_ros_test.py'),'--timeout','160','--','roslaunch','yh_livo','mapping_livo_loop.launch',
   'params_file:='+str(folder/'sensor.yaml'),'camera_params_file:='+str(src/'camera.yaml'),'direct_bag_path:='+str(src/'input/outbound.bag'),
   'output_dir:='+str(folder),'loop_enabled:=false','seq_name:=hawkins_exp_'+name,'calibration_id:=hawkins_vlp16_mei']
  start=time()
  with (folder/'mapping.log').open('w') as log:
   p=subprocess.run(args,cwd=R,stdout=log,stderr=subprocess.STDOUT)
  if p.returncode or '[ DIRECT BAG ] finished:' not in (folder/'mapping.log').read_text(errors='replace'):
   print(name,'FAILED',p.returncode,flush=True);continue
  print(name,'done',round(time()-start,1),flush=True)
 subprocess.run([sys.executable,str(H/'eval.py'),str(folder/'raw_trajectory.tum')],stdout=(folder/'eval.log').open('w'))
 print((folder/'eval.log').read_text().splitlines()[0],flush=True)
