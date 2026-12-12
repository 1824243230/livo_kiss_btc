"""Read-only outbound projection audit. Invoke from repository root with /usr/bin/python3 -B."""
import csv, sys, struct
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from collections import defaultdict

def a_rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def fields(row,k):
    return np.array([float(row[t]) for t in k.split()])

def rig():
    camera=yaml.safe_load(Path("validation/hawkins_v2/camera.yaml").read_text())['camera']
    sensor=yaml.safe_load(Path("validation/hawkins_p0_20261212_1446/B/sensor.yaml").read_text())['extrin_calib']
    Rci=np.array(sensor['Rcl']).reshape(3,3) @ np.array(sensor['extrinsic_R']).reshape(3,3).T
    tci=np.array(sensor['Pcl']) - Rci@np.array(sensor['extrinsic_T'])
    fs=fields(camera,"fx fy")
    cs=fields(camera,"cx cy")
    return Rci,tci,fs,cs

def load(r):
    Rci,tci,fs,cs=rig()
    poses={}
    for row in a_rows(r/"keyframes.csv"):
        R=Rci@Rotation.from_quat(fields(row,'qx qy qz qw')).as_matrix().T
        poses[int(row['stamp_ns'])]=(R,tci-R@fields(row,'px py pz'))
    with (r/"optimized_map.pcd").open('rb') as f:
        for line in f:
            if line.startswith(b'DATA binary'):break
        xyz=np.fromfile(f,np.float32).reshape(-1,4)[:,:3]
    kd=cKDTree(xyz)
    return poses,fs,cs,kd

def report(x,label):
    a=np.asarray(x)
    print(label,len(a),"p50 p95 max",np.round(np.percentile(a,[50,95,100]),4))

def outbound_poses(mapping):
    # TUM clock is float seconds, while coverage.csv records exact image IDs.
    Rci,tci,_,_=rig()
    rows=a_rows(mapping/'coverage.csv')
    poses=np.loadtxt(mapping/'optimized_trajectory.tum')
    assert len(poses)==len(rows)
    result={}
    for row,p in zip(rows,poses):
        assert abs(p[0]-int(row['stamp_ns'])*1.e-9)<1.e-6
        R=Rci@Rotation.from_quat(p[4:8]).as_matrix().T
        result[int(row['header_ns'])]=(R,tci-R@p[1:4])
    return result

def main():
    root=Path(sys.argv[1])
    path=Path(sys.argv[2])
    poses,fs,cs,kd=load(root)
    rows=a_rows(root/'tracks.csv')
    tracks={}
    for r in rows:
        tracks[int(r['image_ns']),int(r['track_id'])]=(int(r['keyframe_ns']),fields(r,'u v'))
    obs=defaultdict(list)
    with path.open('rb') as f:
        fmt=f.readline().decode().split()[0]
        assert fmt in ('SALIVO/RAY/ORB/1','SALIVO/RAY/ORB/2','SALIVO/RAY/ORB/3')
        nr,nv=struct.unpack('<QQ',f.read(16))
        if not fmt.endswith('/1'):
            w,h=struct.unpack('<II',f.read(8))
            mask=np.frombuffer(f.read(w*h),np.uint8)
            print('mask pixels',mask.size,'excluded',(mask==0).sum())
        f.seek(40*nr,1)
        for i in range(nv):
            im,key,*rest=struct.unpack('<QQ6d32s',f.read(96))
            xyz,cam,desc=np.array(rest[:3]),np.array(rest[3:6]),rest[6]
            obs[key].append((im,xyz,cam,desc))
    baseline=[]
    reprojections=[]
    nearest=[]
    distbits=[]
    parallaxes=[]
    for key,views in obs.items():
        im1,x1,c1,d1=views[0]
        b=max(np.linalg.norm(c-c1) for _,_,c,_ in views)
        if b<.1:continue
        nearest.append(kd.query(x1)[0])
        baseline.append(b)
        parallaxes.append(np.degrees(np.arccos(np.clip(min((x1-c1)@(x-c)/np.linalg.norm(x1-c1)/np.linalg.norm(x-c) for _,x,c,_ in views),-1,1))))
        for im,x,c,d in views:
            if im!=im1:
                distbits.append(sum(bin(a^z).count('1') for a,z in zip(d1,d)))
            if fmt.endswith("/1") and (im,key) in tracks:
                st,pix=tracks[im,key]
                R,t=poses[st]
                X=R@x+t
                assert np.linalg.norm(-R.T@t-c)<1e-4
                reprojections.append(np.linalg.norm(X[:2]/X[2]*fs+cs-pix))
    if reprojections:
        report(reprojections,'reprojection vs original LK pixels [px]')
    print('tracks',len(obs),'multi-view',len(baseline),'observations',nv)
    report(nearest,'distance to frozen map [m]')
    report(baseline,'baseline [m]')
    report(parallaxes,'parallax [deg]')
    report(distbits,'Hamming bits to first descriptor in track')
    print('greater than .3m from map',sum(x>.3 for x in nearest),'descriptor disagreements >64 bits',sum(t>64 for t in distbits))
if __name__=='__main__':main()
