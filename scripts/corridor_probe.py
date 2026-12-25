"""Offline signal availability diagnostic only. Not a trajectory or an acceptance run."""
import argparse
import csv
import ctypes as c
from pathlib import Path
import numpy as np
import rosbag
from scipy.spatial import cKDTree

from corridor_score import cloud,axis_error,read,cli,h,require,sha,dump


def normals(xyz):
    # Undirected, single-scan PCA for this diagnostic, no map association.
    valid=xyz[np.isfinite(xyz).all(axis=1)&(np.linalg.norm(xyz,axis=1)>.6)]
    _,index=np.unique(np.floor(valid/.28).astype(np.int32),axis=0,return_index=True)
    scan=valid[index]
    distance,nn=cKDTree(valid).query(scan,k=24)
    support=valid[nn]
    support-=support.mean(axis=1,keepdims=True)
    vals,vectors=np.linalg.eigh(support.transpose(0,2,1)@support)
    select=(vals[:,0]<.08*vals[:,1])&(vals[:,1]>.01)&(distance[:,-1]<.8)
    return np.ascontiguousarray(np.column_stack((scan[select],vectors[select,:,0])),dtype='d')


def run(root,shuffle=False):
    label="probe_shuffle" if shuffle else "probe"
    rng=np.random.default_rng(6537)
    lib=c.CDLL(str((root/'probe.so').resolve()))
    lib.newProbe.restype=c.c_void_p
    lib.deleteProbe.argtypes=[c.c_void_p]
    data=np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS')
    lib.probeScan.argtypes=[c.c_void_p,c.c_uint64,c.c_int,data,c.c_int,data,data]
    lib.probeScan.restype=None
    path=cli.DATA/'livo.bag'
    require(sha(path)==cli.BAG_SHA,'bag mismatch')
    obj=lib.newProbe()
    result=[]
    with rosbag.Bag(str(path)) as bag:
        for _,msg,t in bag.read_messages(topics=[h.TOPICS[2]]):
            z=cloud(msg)
            rows=normals(z['p'][::3].astype(float))
            aux=z[1::3]
            pts=np.ascontiguousarray(np.column_stack((aux['p'],np.arange(1,len(z),3),aux['ring'],
                                                      aux['time'],aux['intensity'])),dtype='d')
            if shuffle:
                for ring in range(16):
                    take=pts[:,4]==ring
                    pts[take,6]=rng.permutation(pts[take,6])
            stats=np.zeros(12)
            lib.probeScan(obj,t.to_nsec(),len(rows),rows,len(pts),pts,stats)
            result.append((t.to_nsec(),stats))
            if len(result)%500==0:
                print('Processed',len(result),flush=True)
    lib.deleteProbe(obj)
    # The held-out estimate is opened only after all classifications are finished.
    held=h.read_table(root/'holdout.csv')
    require(sha(root/'holdout.csv')==read(root/'holdout.json')['table'] and
            len(held)==len(result)==2777,'missing scans')
    import yaml
    R=np.array(yaml.safe_load(cli.inputs()['config'].read_text())['extrin_calib']['extrinsic_R']).reshape(3,3)
    angles=[]
    with (root/(label+'.csv')).open('x') as out:
        writer=csv.writer(out)
        writer.writerow(['scan','known','weak','confirmed','x','y','z','corners','profiles',
                         'corner_pairs','profile_pairs','ambiguous','rejected','angle_deg'])
        for row,(t,stats) in zip(held,result):
            require(int(row['scan_ns'])==t,'scan mismatch')
            angle=''
            if stats[2] and row['x']:
                angle=axis_error(R@stats[3:6],[float(row[k]) for k in 'xyz'])
                angles.append(angle)
            writer.writerow([t,*stats,angle])
    data=np.array([a for _,a in result])
    report=dict(scans=len(data),known=int(data[:,0].sum()),single=int((data[:,1]==1).sum()),
                confirmed=int(data[:,2].sum()),compared=len(angles),groups=data[:,6:10].sum(axis=0).astype(int).tolist(),
                pair_scans=(data[:,8:10]>0).sum(axis=0).tolist(),
                angle_percentiles=np.percentile(angles,[50,95]).tolist() if angles else [],
                within15=int(sum(a<=15 for a in angles)),sha=sha(root/(label+'.csv')))
    dump(root/(label+'.json'),report)
    print(report)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    parser.add_argument('--shuffle',action='store_true')
    args=parser.parse_args()
    run(args.root,args.shuffle)
