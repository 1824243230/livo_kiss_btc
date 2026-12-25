"""Independent offline LiDAR check. Never used as input to the estimator."""
import csv
from pathlib import Path
import numpy as np
import yaml

import hawkins_corridor_lio as cli
from hawkins_recovery import TOPICS, require, dump, sha


def plane(points,mask_dir,rng):
    # A different estimator from the online grid. Hypothesize planes on a
    # random subsample, then refine on all held-out returns from one scan.
    if len(points)<100:
        return None
    triples=points[rng.integers(len(points),size=(250,3))]
    normals=np.cross(triples[:,1]-triples[:,0],triples[:,2]-triples[:,0])
    normals/=np.maximum(1e-9,np.linalg.norm(normals,axis=1,keepdims=True))
    centers=np.sum(normals*triples[:,0],axis=1)
    ok=mask_dir(normals,centers)&(np.linalg.norm(normals,axis=1)>.99)
    normals,centers=normals[ok],centers[ok]
    if not len(normals):
        return None
    sample=points[rng.integers(len(points),size=512)]
    counts=(np.abs(sample@normals.T-centers)<.06).sum(axis=0)
    k=np.argmax(counts)
    n,d=normals[k],centers[k]
    for _ in range(2):
        pts=points[np.abs(points@n-d)<.06]
        if len(pts)<70:
            return None
        vals,basis=np.linalg.eigh(np.cov(pts.T))
        if vals[1]<.015:
            return None
        n=basis[:,0]
        d=pts.mean(axis=0)@n
    if not mask_dir(n[None],np.array([d]))[0]:
        return None
    return n,d,len(pts)


def fit_axis(p,seed):
    rng=np.random.default_rng(seed)
    p=p[np.isfinite(p).all(axis=1)&(np.linalg.norm(p,axis=1)<15)]
    ground=plane(p[p[:,2]<-.12],lambda n,d:(abs(n[:,2])>.93)&(d*n[:,2]<-.1),rng)
    if not ground:
        return None
    g,h,_=ground
    sides=p[np.abs(p@g-h)>.15]
    wall=plane(sides,lambda n,d:(abs(n@g)<.15)&(abs(d)>.4),rng)
    if not wall:
        return None
    a,da,_=wall
    other=plane(sides[(sides@a)*np.sign(da)<-.3],
                lambda n,d:(abs(n@a)>.97)&(abs(n@g)<.15)&(abs(d)>.4),rng)
    if not other:
        return None
    b,db,_=other
    if da*db*(a@b)>=0:
        return None
    axis=np.cross(g,a+b*np.sign(a@b))
    return axis/np.linalg.norm(axis)


def prepare(root):
    import rosbag
    from corridor_score import cloud
    root=Path(root)
    path=cli.DATA/'livo.bag'
    require(cli.BAG_SHA==sha(path),'unknown source')
    cfg=yaml.safe_load(cli.inputs()['config'].read_text())['extrin_calib']
    R=np.array(cfg['extrinsic_R']).reshape(3,3)
    t=np.array(cfg['extrinsic_T'])
    table=root/'holdout.csv'
    raw=root/'held_points.bin'
    begin=0
    hits=0
    with rosbag.Bag(str(path)) as bag,table.open('x') as out,raw.open('xb') as data:
        writer=csv.writer(out)
        writer.writerow(['scan_ns','begin','count','x','y','z'])
        for i,(_,msg,stamp) in enumerate(bag.read_messages(topics=[TOPICS[2]]),1):
            selected=cloud(msg)[2::3].copy()
            selected.tofile(data)
            axis=fit_axis(selected['p']@R.T+t,i)
            if axis is not None:
                hits+=1
            writer.writerow([stamp.to_nsec(),begin,len(selected),*(axis if axis is not None else ('','',''))])
            begin+=len(selected)
    require(i==2777,'incomplete sensor log')
    result=dict(scans=i,hits=hits,points=begin,table=sha(table),raw=sha(raw),bag=cli.BAG_SHA)
    dump(root/'holdout.json',result)
    print(result)


if __name__=='__main__':
    import sys
    prepare(sys.argv[1])


def estimate_shift(a,b,axis,reflectance):
    """Check the two finite supports using a bidirectional nearest-point cost.

    This purposely uses neither the online intersection model nor the online
    interpolated profiles. Points must come from the withheld part of each cut.
    """
    from scipy.spatial import cKDTree
    if min(len(a),len(b))<12:
        return None
    def features(pts):
        if not reflectance:
            return pts[:,:3]
        intensity=pts[:,3].copy()
        for ring in np.unique(pts[:,4]):
            idx=pts[:,4]==ring
            intensity[idx]-=np.median(intensity[idx])
        return np.column_stack((pts[:,:3],.006*intensity,pts[:,4]))
    x,y=features(a),features(b)
    d=np.zeros(x.shape[1])
    d[:3]=axis
    grid=np.linspace(-.4,.4,41)
    def cost(points,target):
        shifted=points[None]+grid[:,None,None]*d
        dist=cKDTree(target).query(shifted)[0]
        return np.mean(np.minimum(dist,.20)**2,axis=1)
    value=cost(x,y)+cost(y,x)[::-1]
    best=int(np.argmin(value))
    if best in (0,len(grid)-1) or value[best]>.03:
        return None
    sides=value[np.abs(grid-grid[best])>.08]
    if np.min(sides)<value[best]*1.15 or np.ptp(value)<.002:
        return None
    sigma=max(.02,np.count_nonzero(value<=1.1*value[best])*.01)
    return float(grid[best]),float(sigma)


def compare_run(root,out):
    import json
    from hawkins_recovery import read_table,ODOM
    events=read_table(out/'corridor_events.csv')
    observations=read_table(out/'observations.csv')
    publications=[json.loads(x) for x in (out/'observer.jsonl').read_text().splitlines()]
    poses=[x['pose'] for x in publications if x['topic']==ODOM]
    return compare_support(root,events,observations,poses,read_table(out/'corridor_sources.csv'),
                           yaml.safe_load((out/'config.yaml').read_text()))


def compare_support(root,events,observations,poses,sources,cfg):
    from collections import defaultdict
    from scipy.spatial.transform import Rotation
    from corridor_score import axis_error
    from hawkins_recovery import read_table
    require(len(events)==len(observations)==len(poses),'unbound held observations')
    scans=read_table(root/'holdout.csv')
    lookup={int(r['scan_ns']):r for r in scans}
    stamps=np.array(list(lookup))
    dtype=[('p','<f4',3),('intensity','<f4'),('ring','<u2'),('time','<f4')]
    raw=np.memmap(root/'held_points.bin',mode='r',dtype=dtype)
    R=np.array(cfg['extrin_calib']['extrinsic_R']).reshape(3,3)
    T=np.array(cfg['extrin_calib']['extrinsic_T'])
    angles=[]
    eligible=0
    states={}
    for i,(e,obs,p) in enumerate(zip(events,observations,poses)):
        t=int(e['event'])
        rot=Rotation.from_quat(p[3:]).as_matrix()
        before=np.array([float(obs[f'predicted_position{k}']) for k in range(3)])
        axis=np.array([float(e[k]) for k in ('wx','wy','wz')])
        states[t]=(rot,np.array(p[:3]),before,axis)
        if e['confirmed']!='1':
            continue
        eligible+=1
        idx=np.searchsorted(stamps,t,side='right')-1
        if idx>=0 and t-stamps[idx]<200000000 and scans[idx]['x']:
            angles.append(axis_error(axis,rot@np.array([float(scans[idx][k]) for k in 'xyz'])))
    groups=defaultdict(list)
    for r in sources:
        groups[int(r['event']),int(r['source'])].append(r)

    def reconstruct(rows,role,t):
        # Laser returns are interlaced. Use the closest same-ring *held*
        # acquisition, never a regular/auxiliary sample or its intensity.
        ids=set()
        for row in rows:
            if row['role']!=role:
                continue
            scan=lookup[int(row['scan_ns'])]
            begin,count=int(scan['begin']),int(scan['count'])
            center=(int(row['index'])-2)//3
            for k in sorted(range(max(0,center-8),min(count,center+9)),key=lambda i:abs(3*i+2-int(row['index']))):
                if raw[begin+k]['ring']==int(row['ring']):
                    ids.add(begin+k)
                    break
        if not ids:
            return np.empty((0,5))
        data=raw[sorted(ids)]
        rot,predicted_end,pre,_=states[t]
        location=pre if role=='current' else predicted_end
        xyz=(data['p']@R.T+T)@rot.T+location
        pts=np.column_stack((xyz,data['intensity'],data['ring']))
        return pts[np.isfinite(pts).all(axis=1)]

    report=dict(eligible=eligible,compared=len(angles),within15=int(sum(x<=15 for x in angles)),
                angle_p50_p95=np.percentile(angles,[50,95]).tolist() if angles else [])
    rng=np.random.default_rng(769)
    for kind,label in [('1','structure'),('2','intensity')]:
        tested=shuffled=agree=0
        errors=[]
        for (t,_),rows in groups.items():
            first=rows[0]
            if first['kind']!=kind:
                continue
            tested+=1
            x=reconstruct(rows,'current',t)
            y=reconstruct(rows,'history',int(first['reference']))
            axis=states[t][-1]
            match=estimate_shift(x,y,axis,kind=='2')
            if match is None:
                continue
            actual,sigma=match
            expected=float(first['shift'])
            errors.append(actual-expected)
            tolerance=2.58*np.sqrt(float(first['variance'])+sigma**2)
            agree+=int(abs(actual-expected)<=tolerance and
                       (actual*expected>=0 or abs(actual)<sigma or abs(expected)<sigma))
            if kind=='2':
                for ring in np.unique(y[:,4]):
                    ix=y[:,4]==ring
                    y[ix,3]=rng.permutation(y[ix,3])
                null=estimate_shift(x,y,axis,True)
                shuffled+=int(null is not None and abs(null[0]-expected)<=tolerance)
        # An uncorrected held scan and the live deskewed cut are not
        # interchangeable. Treat this as a consistency diagnostic only.
        report[label]=dict(total=tested,matched=len(errors),rejected=tested-len(errors),
            agree=agree,shuffle_agree=shuffled,bias_m=float(np.mean(errors)) if errors else None,
            consistent=bool(errors and agree==tested and (kind=='1' or shuffled<agree)))
    return report
