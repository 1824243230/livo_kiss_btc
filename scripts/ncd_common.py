"""NCD evidence files, rigid transforms and reference trajectories."""
import csv
from decimal import Decimal, InvalidOperation
import hashlib
import json
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp
from scipy.spatial import cKDTree

NS = 10**9
MAX_GAP = 200_000_000


def new_dir(path):
    Path(path).mkdir(parents=True, exist_ok=False)


def write_json(path, data):
    path = Path(path)
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as out:
        try:
            json.dump(data, out, ensure_ascii=False, indent=2, allow_nan=False)
            out.write('\n')
            out.flush()
            os.replace(out.name, path)
        finally:
            if os.path.exists(out.name):
                os.unlink(out.name)


def read_json(path):
    return json.loads(Path(path).read_text())


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(4*1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def ns(value):
    try:
        return int(Decimal(str(value)) * NS)
    except (InvalidOperation, ValueError, OverflowError) as exc:
        raise ValueError('invalid timestamp: %r' % value) from exc


def pose(xyz, quaternion):
    if not np.isfinite(xyz).all() or not np.isfinite(quaternion).all():
        raise ValueError('nonfinite pose')
    if not np.isclose(np.linalg.norm(quaternion), 1., atol=.01):
        raise ValueError('invalid quaternion')
    out = np.eye(4)
    out[:3,:3] = Rotation.from_quat(quaternion).as_matrix()
    out[:3,3] = xyz
    return out


def rigid(matrix):
    t = np.asarray(matrix, dtype=float)
    if (t.shape != (4,4) or not np.isfinite(t).all() or
            not np.allclose(t[3], [0,0,0,1]) or
            not np.allclose(t[:3,:3].T @ t[:3,:3], np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(t[:3,:3]), 1., atol=1e-5)):
        raise ValueError('invalid SE(3) transform')
    return t


def base_imu(path):
    if not path:
        raise ValueError('missing Base -> Alphasense IMU calibration')
    # A fixed URDF joint origin gives T_parent_child, in metres and RPY radians.
    path = Path(path)
    root = ET.parse(path).getroot()
    def origin_matrix(origin):
        xyz = '0 0 0' if origin is None else origin.get('xyz','0 0 0')
        rpy = '0 0 0' if origin is None else origin.get('rpy','0 0 0')
        angles = [np.pi if word == '${pi}' else float(word) for word in rpy.split()]
        t = np.eye(4)
        t[:3,3] = list(map(float,xyz.split()))
        t[:3,:3] = Rotation.from_euler('xyz',angles).as_matrix()
        return rigid(t)
    if path.name == 'halo.urdf.xacro':
        mount = root.find("{http://www.ros.org/wiki/xacro}alphasense[@parent='base']/origin")
        macro = ET.parse(path.with_name('alphasense.urdf.xacro'))
        joint = macro.find(".//joint[@name='imu_joint']")
        if (mount is None or joint is None or joint.find('parent').get('link')!='alphasense_mount'
                or joint.find('child').get('link')!='imu_link'):
            raise ValueError('unrecognized HALO xacro chain')
        return origin_matrix(mount) @ origin_matrix(joint.find('origin'))
    parents = {}
    for j in root.findall('joint'):
        if j.get('type') != 'fixed':
            continue
        origin = j.find('origin')
        child = j.find('child').get('link')
        if child in parents:
            raise ValueError('duplicate URDF child '+child)
        parents[child] = j.find('parent').get('link'), origin_matrix(origin)
    t, link, seen = np.eye(4), 'imu_link', set()
    while link != 'base':
        if link in seen or link not in parents:
            raise ValueError('missing fixed base/imu_link chain')
        seen.add(link)
        link, step = parents[link]
        t = step @ t
    return t


def errors(reference, estimate):
    delta = np.linalg.inv(reference) @ estimate
    return float(np.linalg.norm(delta[:3,3])), float(np.degrees(Rotation.from_matrix(delta[:3,:3]).magnitude()))


class Trajectory:
    def __init__(self, times, poses):
        self.times = np.asarray(times, dtype=np.int64)
        self.poses = np.asarray(poses, dtype=float)
        if not len(self.times) or len(self.times)!=len(self.poses) or np.any(np.diff(self.times)<=0):
            raise ValueError('trajectory times empty, duplicate or nonmonotonic')

    def at(self, stamp):
        i = int(np.searchsorted(self.times,stamp))
        if i<len(self.times) and self.times[i]==stamp:
            return self.poses[i]
        if i==0 or i==len(self.times):
            return None
        a,b = self.times[i-1:i+1]
        if b-a>MAX_GAP:
            return None
        fraction = float(stamp-a)/(b-a)
        t = np.eye(4)
        pair = self.poses[i-1:i+1]
        t[:3,:3] = Slerp([0,1],Rotation.from_matrix(pair[:,:3,:3]))(fraction).as_matrix()
        t[:3,3] = (1-fraction)*pair[0,:3,3]+fraction*pair[1,:3,3]
        return t


def read_gt(path, transform):
    times, poses = [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            times.append(int(row['#sec'])*NS+int(row['nsec']))
            p = pose([float(row[k]) for k in ('x','y','z')],[float(row[k]) for k in ('qx','qy','qz','qw')])
            poses.append(p @ transform)
    return Trajectory(times,poses)


def read_tum(path):
    times, poses = [], []
    with open(path) as f:
        for line in f:
            if not line.strip() or line.lstrip().startswith('#'):
                continue
            stamp, *v = line.split()
            if len(v)!=7:
                raise ValueError('invalid TUM row')
            times.append(ns(stamp))
            poses.append(pose(list(map(float,v[:3])),list(map(float,v[3:]))))
    return Trajectory(times,poses)


def noncollinear_positions(points):
    points = np.asarray(points)
    if len(points) < 3:
        raise ValueError('need three noncollinear matched positions')
    centered = points - points.mean(axis=0)
    if np.linalg.matrix_rank(centered) < 2:
        raise ValueError('need three noncollinear matched positions')
    return centered


def fit_rigid(src, dst):
    src, dst = np.asarray(src), np.asarray(dst)
    a, b = noncollinear_positions(src), noncollinear_positions(dst)
    u, _, vt = np.linalg.svd(a.T @ b)
    sign = np.linalg.det(vt.T @ u.T)
    r = vt.T @ np.diag([1,1,sign]) @ u.T
    t = np.eye(4)
    t[:3,:3], t[:3,3] = r, dst.mean(axis=0)-r@src.mean(axis=0)
    return t


def align_easy(mapped, truth, split):
    parts = [[],[]]
    for stamp,p in zip(mapped.times,mapped.poses):
        ref = truth.at(stamp)
        if ref is not None:
            parts[int(stamp>=split)].append((int(stamp), p, ref))
    result = {'usable':False,'fit_count':len(parts[0]),'holdout_count':len(parts[1])}
    try:
        t = fit_rigid([p[:3,3] for _,p,_ in parts[0]], [g[:3,3] for _,_,g in parts[0]])
        # Validate held-out geometric coverage, using only the first-lap transform.
        noncollinear_positions([p[:3,3] for _,p,_ in parts[1]])
        noncollinear_positions([g[:3,3] for _,_,g in parts[1]])
    except (ValueError,np.linalg.LinAlgError) as e:
        result['reason']=str(e)
        return result
    result.update(transform=t.tolist(), support=[])
    for name,points in zip(('fit','holdout'),parts):
        residuals = [errors(g,t@p) for _,p,g in points]
        result[name+'_samples'] = [[r[0],*e] for r,e in zip(points,residuals)]
        result[name+'_p95'] = np.percentile(residuals,95,axis=0).tolist()
        if name=='holdout':
            result['support']=[g[:3,3].tolist() for (_,_,g),(d,a) in zip(points,residuals) if d<=.1 and a<=1.]
    d,a=result['holdout_p95']
    result['usable']= d<=.1 and a<=1. and bool(result['support'])
    if not result['usable']:
        result['reason']='Prior map holdout alignment exceeds tolerance'
    return result


def world_error(fit, truth, stamp, estimate):
    ref=truth.at(stamp)
    if not fit.get('usable') or ref is None:
        return None
    if np.min(np.linalg.norm(np.asarray(fit['support'])-ref[:3,3],axis=1))>8:
        return None
    return errors(ref,np.asarray(fit['transform'])@estimate)


def read_cloud(path):
    with open(path,'rb') as f:
        header={}
        while True:
            line=f.readline(65536)
            if not line or len(line)>=65536:
                raise ValueError('invalid PCD header')
            parts=line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0].upper()]=parts[1:]
            if parts[0].upper()=='DATA':
                break
        fields=header['FIELDS']
        size=list(map(int,header['SIZE']))
        types=header['TYPE']
        counts=list(map(int,header.get('COUNT',['1']*len(fields))))
        n=int(header['POINTS'][0])
        if n<0 or len({len(fields),len(size),len(types),len(counts)})!=1:
            raise ValueError('invalid PCD dimensions')
        indices=[fields.index(k) for k in ('x','y','z')]
        if any(counts[i]!=1 or types[i]!='F' or size[i] not in (4,8) for i in indices):
            raise ValueError('invalid PCD xyz fields')
        if n==0:
            return np.empty((0,3))
        mode=header['DATA'][0]
        if mode=='binary':
            dtype=np.dtype([(k,'<'+{'F':'f','U':'u','I':'i'}[t]+str(s),(c,)) for k,t,s,c in zip(fields,types,size,counts)])
            data=np.fromfile(f,dtype=dtype,count=n)
            if len(data)!=n:
                raise ValueError('truncated PCD')
            xyz=np.column_stack([data[k][:,0] for k in ('x','y','z')])
        elif mode=='ascii':
            columns=np.cumsum([0]+counts[:-1])
            xyz=np.loadtxt(f,usecols=[columns[i] for i in indices],ndmin=2)
            if len(xyz)!=n:
                raise ValueError('PCD point count mismatch')
        else:
            raise ValueError('unsupported PCD encoding '+mode)
        return xyz[np.isfinite(xyz).all(axis=1)]


def map_identity(path, calibration, expected=None):
    path=Path(path)
    side=Path(str(path)+'.yaml')
    meta=yaml.safe_load(side.read_text())
    g=np.asarray(meta['gravity'],dtype=float)
    if (meta['frame_id']!='map' or meta['units']!='m' or meta['calibration_id']!=calibration
            or not meta['version'] or g.shape!=(3,) or not np.isfinite(g).all()
            or abs(np.linalg.norm(g)-9.81)>.5 or not len(read_cloud(path))):
        raise ValueError('invalid map metadata, calibration or cloud')
    identity=dict(pcd=sha(path),metadata=sha(side),version=meta['version'],calibration_id=calibration)
    btc=Path(str(path)+'.btc')
    if btc.exists():
        identity['btc']=sha(btc)
    if expected is not None and identity!=expected:
        raise ValueError('frozen map identity mismatch')
    return identity


def voxel(points, leaf=.2):
    cells, ids=np.unique(np.floor(points/leaf).astype(np.int64),axis=0,return_inverse=True)
    sums=np.zeros((len(cells),3))
    np.add.at(sums,ids,points)
    return sums/np.bincount(ids)[:,None]


def overlap(a,b):
    return [float(np.mean(cKDTree(x).query(y)[0]<=.4)) for x,y in [(a,b),(b,a)]]
