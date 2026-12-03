"""Independent synthetic motion observations and cache-equivalence controls."""
import argparse
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

import ncd_common as c
import motion_ncd_study as historic
import ncd_motion_stage2 as study


def run(prepared,out):
    sys.path.insert(0,str(study.a.PACKAGE/'tests'))
    from generate_localization_fixtures import write_cloud as write_ascii
    def write_cloud(path, points):
        write_ascii(path, list(map(tuple,points)))
    config=c.read_json(prepared/'blind.json')['parameters']
    config.update(match_timeout=240.,frame_id='map')
    c.new_dir(out)
    reference=np.eye(4);reference[:3,:3]=Rotation.from_euler('z',.29).as_matrix()
    reference[:3,3]=[3.4,2.1,.63]
    layout=72651
    points=historic.sampled_room(7121,layout)
    query=dict(offset_s=0,gravity=[0.,0.,-9.81],verification=[])
    for i,travel in enumerate((0.,.7,1.4,5.6,15.4)):
        relative=np.eye(4);relative[0,3]=travel
        pose=reference@relative
        observed=(historic.sampled_room(9372+i,layout)-pose[:3,3])@pose[:3,:3]
        path=out/('observation-%d.pcd'%i);write_cloud(path,observed)
        if i:
            query['verification'].append(dict(id=i,cloud=str(path),relative=relative.tolist(),
                                             wait_seconds=travel/1.5,travel_m=travel,turn_deg=0.))
        else:query['cloud']=str(path)
    c.write_json(out/'reference.json',dict(reference=reference.tolist()))
    # Map anchors are fixed in the map frame, independently of the query's reference pose.
    anchor=np.eye(4);anchor[:3,3]=[4.,3.,1.]
    cloud=out/'submap.pcd';write_cloud(cloud,points-anchor[:3,3])
    for name,locations in [('unique',[0.]),('repeated',[0.,30.])]:
        folder=out/name;folder.mkdir()
        mapped=folder/'map.pcd';write_cloud(mapped,np.concatenate([points+[x,0.,0.] for x in locations]))
        metadata=Path(str(mapped)+'.yaml')
        metadata.write_text(yaml.safe_dump(dict(units='m',frame_id='map',version='polar-'+name,
                                        calibration_id='stage2-control',gravity=[0.,0.,-9.81])))
        nodes=[]
        for i,x in enumerate(locations):
            pose=anchor.copy();pose[0,3]+=x
            nodes.append(dict(id=i,cloud=str(cloud),pose=pose.tolist(),gravity=[0.,0.,-9.81]))
        index=folder/'index.json';bank=folder/'bank.bin'
        c.write_json(index,dict(nodes=nodes))
        subprocess.run([str(study.a.BIN/'ncd_motion_match'),'--index',str(index),str(bank)],check=True)
        # Independent map/scan sampling. Labels are withheld from every worker plan.
        bindings={str(p):c.sha(p) for p in [mapped,metadata,cloud,bank,index]+list(out.glob('observation-*.pcd'))}
        for cache in ('off','cold','warm'):
            plan=dict(parameters=config,queries=[query],strategy='polar',cache=cache,map=str(mapped),
                      bank=str(bank),calibration_id='stage2-control')
            study.execute(folder/cache,plan,bindings)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepared',required=True,type=Path);parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    run(args.prepared.resolve(),args.output.resolve())
