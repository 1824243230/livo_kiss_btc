"""Observe actual ROS topics for one fresh 1x fixed-map replay."""
import sys
from pathlib import Path
from prepare import HERE, ROOT, read, write
sys.path.insert(0,str(ROOT/'scripts'))
import ncd_common as c
import ncd_replay
import evaluate_ncd
import rosbag

def capture(name, profile_file=None, binding=None):
    start,length,motion=c.read_json(HERE/'plans.json')[name]
    split=c.read_json(HERE/'input'/f'{name}.json')
    prior=HERE/'outbound/mapping/optimized_map.pcd'
    trial=HERE/'localization'/name if not profile_file else HERE/'experiments'/Path(profile_file).stem/name
    bag=HERE/'input'/f'{name}.bag'
    expected=None
    if binding:
        from run_comparison import validate_binding
        spec=c.read_json(binding)
        prior, trial, profile_file = validate_binding(Path(binding), spec, name)
        expected=spec['map']
    identity=c.map_identity(prior,'hawkins_vlp16_mei',expected)
    c.new_dir(trial)
    with rosbag.Bag(str(bag)) as b:
        info=dict(bag=str(bag),begin=b.get_start_time(),end=b.get_end_time())
    assert info['begin']>split['turn']/1e9 and info['end']-info['begin']>length-.1
    sensor=read(HERE/'sensor.yaml')
    sensor['evo']['seq_name']='hawkins_'+name
    write(trial/'sensor.yaml',sensor)
    streams=sensor['common']
    profile=dict(lidar=streams['lid_topic'],imu=streams['imu_topic'],image=streams['img_topic'])
    c.write_json(trial/'manifest.json',dict(sequences=dict(hawkins=info),profile=profile,thresholds=dict(clock_wait_s=3)))
    c.write_json(trial/'request.json',dict(offset=0.,start_s=start,motion_query=motion,map=identity,
        bag_sha256=c.sha(bag),input_counts=split['count']))
    cmd=['roslaunch','yh_livo','localization.launch','map_path:='+str(prior),'calibration_id:=hawkins_vlp16_mei',
         'sensor_params_file:='+str(trial/'sensor.yaml'),'camera_params_file:='+str(HERE/'camera.yaml'),
         'localization_overrides_file:='+str(Path(profile_file).resolve() if profile_file else ROOT/'src/yh_livo/config/hawkins_localization.yaml'),
         'motion_query:='+str(motion).lower(),'use_sim_time:=true','output_dir:='+str(trial)]
    c.write_json(trial/'params.json',evaluate_ncd.effective(cmd))
    rc=ncd_replay.capture(trial,trial,query='hawkins',prior=prior,launch_command=cmd)
    print(name,c.read_json(trial/'capture.json'),flush=True)
    c.map_identity(prior,'hawkins_vlp16_mei',identity)
    return rc

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('name')
    parser.add_argument('profile_file',nargs='?')
    parser.add_argument('--binding')
    sys.exit(capture(**vars(parser.parse_args())))
