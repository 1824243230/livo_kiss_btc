"""Offline cam0 checks on the surviving places of a sealed NCD geometric search."""
import argparse
import csv
import hashlib
import time
import zipfile
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree

import ncd_common as c
import ncd_loop_study as loops
import ncd_loop_repair as repair
import score_accuracy_ncd as scoring

# Freeze once for both competitors, all frames and controls.
RULES=dict(association_px=2.5,depth_cell_px=8,depth_margin_m=.35,
           ratio=.75,min_inliers=18,min_cells=6,min_frames=2,
           support_m=.30,support_deg=4.,contradiction_m=1.,contradiction_deg=12.,
           max_shift_m=4.,max_turn_deg=35.,reprojection_px=3.)


def visual_decision(complete,evidence):
    if not complete:return 'incomplete'
    if not evidence:return 'no_match'
    if evidence.count('support')==1 and evidence.count('contradiction')==len(evidence)-1:
        return 'unique'
    return 'ambiguous' if len(evidence)>1 else 'insufficient'


def model(params):
    pre='/laserMapping/'
    def at(key):return params[pre+key]
    if at('camera/model')!='EquidistantCamera' or at('camera/scale')!=1:
        raise ValueError('unsupported camera model or scale')
    K=np.array([[at('camera/fx'),0,at('camera/cx')],[0,at('camera/fy'),at('camera/cy')],[0,0,1.]])
    D=np.array([at('camera/k%d'%i) for i in range(1,5)])
    def extr(r,t):
        m=np.eye(4);m[:3,:3]=np.asarray(at('extrin_calib/'+r)).reshape(3,3);m[:3,3]=at('extrin_calib/'+t)
        return c.rigid(m)
    Tci=extr('Rcl','Pcl')@np.linalg.inv(extr('extrinsic_R','extrinsic_T'))
    mask=params.get(pre+'evaluation/image_valid_mask','')
    width,height=at('camera/width'),at('camera/height')
    valid=cv2.imread(mask,cv2.IMREAD_GRAYSCALE) if mask else np.full((height,width),255,np.uint8)
    if valid is None or valid.shape!=(height,width):raise ValueError('wrong camera mask')
    return K,D,Tci,valid


def transform(pose,xyz):
    return xyz@pose[:3,:3].T+pose[:3,3]


def visible(xyz,K,D,mask):
    ids=np.flatnonzero((xyz[:,2]>.4)&(xyz[:,2]<35.))
    if not len(ids):return ids,np.empty((0,2))
    uv=cv2.fisheye.projectPoints(np.ascontiguousarray(xyz[ids]).reshape(-1,1,3),np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
    h,w=mask.shape
    keep=np.isfinite(uv).all(axis=1)&(uv[:,0]>=1)&(uv[:,1]>=1)&(uv[:,0]<w-1)&(uv[:,1]<h-1)
    ids,uv=ids[keep],uv[keep]
    pix=uv.astype(int);keep=mask[pix[:,1],pix[:,0]]>0
    ids,uv,pix=ids[keep],uv[keep],pix[keep]
    cell=RULES['depth_cell_px'];cols=(w+cell-1)//cell
    bins=(pix[:,1]//cell)*cols+pix[:,0]//cell
    zbuf=np.full(cols*((h+cell-1)//cell),np.inf)
    np.minimum.at(zbuf,bins,xyz[ids,2])
    keep=xyz[ids,2]<=zbuf[bins]+RULES['depth_margin_m']
    return ids[keep],uv[keep]


def frame_features(image,mask):
    if image is None or image.shape!=mask.shape:return np.empty((0,2)),np.empty((0,32),np.uint8)
    pts,desc=cv2.ORB_create(nfeatures=1400).detectAndCompute(image,mask)
    if desc is None:return np.empty((0,2)),np.empty((0,32),np.uint8)
    return np.array([p.pt for p in pts]),desc


def images(bag,topic,wanted):
    import rosbag
    wanted=set(wanted);found={}
    if not wanted:return found
    with rosbag.Bag(str(bag)) as stream:
        for _,msg,_ in stream.read_messages(topics=[topic]):
            t=msg.header.stamp.to_nsec()
            if t not in wanted:continue
            if t in found:raise ValueError('duplicate image header')
            found[t]=cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_GRAYSCALE)
            if len(found)==len(wanted):break
    return found


def build(study,capture,group,out):
    source,receipt,manifest=repair.truths(study)
    params=receipt['params'];K,D,Tci,mask=model(params)
    c.new_dir(out)
    if group=='weighted':
        import motion_ncd_study as motion
        import research_ncd
        from scipy.spatial.transform import Rotation
        area=capture/'map';identity=area/'bundle.json';sealed=c.read_json(identity)
        prior=motion.require_sensor_map(area,sealed)
        index=area/'index-input.json'
        if c.sha(index)!=sealed['bindings'][str(index)] or sealed['group']!='weighted':
            raise ValueError('unbound weighted anchors')
        data=c.read_json(index)['nodes']
        raw=loops.snapshot_nodes(scoring.checked(source,receipt,'graph_snapshot.txt'))
        if len(raw)!=len(data):raise ValueError('incorrect anchor count')
        anchor_file=out/'map_anchors.txt'
        with anchor_file.open('w') as f:
            for i,(node,est) in enumerate(zip(raw,data)):
                if est['id']!=i:raise ValueError('wrong anchor ID')
                pose=c.rigid(est['pose'])
                print(node[0],*pose[:3,3],*Rotation.from_matrix(pose[:3,:3]).as_quat(),file=f)
        paths={'map_anchors.txt':anchor_file,'optimized_map.pcd':prior,'optimized_map.pcd.yaml':Path(str(prior)+'.yaml')}
    else:
        identity=capture/'capture.json';seal=c.read_json(identity)
        if seal['source_hash']!=c.sha(source/'replay.json'):raise ValueError('unbound graph source')
        paths={k:scoring.checked(capture,seal,group+'/'+k) for k in ('map_anchors.txt','optimized_map.pcd','optimized_map.pcd.yaml','submaps.csv')}
        (out/'map_anchors.txt').symlink_to(paths['map_anchors.txt'].resolve())
    loops.write_anchor_table(out,source,receipt)
    with (out/'submaps.csv').open() as f:rows=list(csv.DictReader(f))
    times={int(r['id']):int(r['header_ns']) for r in rows if r['stamp_source']=='cam0_header'}
    bag=Path(manifest['sequences']['easy']['bag'])
    if c.sha(bag)!=receipt['bag_sha256']:raise ValueError('changed image bag')
    frames=images(bag,manifest['profile']['image'],times.values())
    track=c.read_tum(paths['map_anchors.txt']);maps=[];descs=[];sources=[]
    for i,stamp in times.items():
        im=frames.get(stamp);uv,desc=frame_features(im,mask)
        if not len(uv):continue
        points=c.read_cloud(scoring.checked(source,receipt,'submaps/%d.pcd'%i))
        ids,pixels=visible(transform(Tci,points),K,D,mask)
        if not len(ids):continue
        dist,idx=cKDTree(pixels).query(uv)
        # A map point has one nearest keypoint in this frame.
        used=set()
        for k in np.argsort(dist,kind='stable'):
            if dist[k]>RULES['association_px']:break
            point=int(ids[idx[k]])
            if point in used:continue
            used.add(point)
            maps.append(transform(track.poses[i],points[point]));descs.append(desc[k]);sources.append(i)
    np.savez_compressed(out/'features.npz',xyz=np.asarray(maps).reshape(-1,3),
                        desc=np.asarray(descs,np.uint8).reshape(-1,32),anchor=np.asarray(sources))
    c.write_json(out/'asset.json',dict(map_sha=c.sha(paths['optimized_map.pcd']),
        metadata_sha=c.sha(paths['optimized_map.pcd.yaml']),map_anchors_sha=c.sha(paths['map_anchors.txt']),
        capture=c.sha(identity),sensor=c.sha(source/'replay.json'),group=group,
        map_files={k:str(v) for k,v in paths.items()},source_bag=receipt['bag_sha256'],
        calibration=receipt['identity']['calibration'],K=K.tolist(),D=D.tolist(),Tci=Tci.tolist(),
        mask_id=hashlib.sha256(mask.tobytes()).hexdigest(),rules=RULES,headers=times,frames=len(frames),
        image_clock=c.sha(out/'submaps.csv'),calibration_params=c.sha(source/'launch.yaml'),
        image_clock_domain='original cam0 header',count=len(maps),features=c.sha(out/'features.npz')))


def pose_evidence(uv,desc,xyz,descriptors,predicted,K,D,Tci,mask):
    cam=Tci@np.linalg.inv(predicted)
    ids,pixels=visible(transform(cam,xyz),K,D,mask)
    info=dict(visible=len(ids),correspondences=0,inliers=0,grid_cells=0,reprojection_median_px=None,
              vote='unknown',reason='insufficient visible correspondences')
    if len(ids)<RULES['min_inliers'] or len(desc)<2:
        info['reason']='too few visible map points or query descriptors';return info
    # Keep one appearance per small 3D voxel, preventing repeated map views from voting twice.
    _,unique=np.unique(np.floor(xyz[ids]/.12).astype(int),axis=0,return_index=True)
    ids=ids[np.sort(unique)]
    if len(ids)<2:return info
    matcher=cv2.BFMatcher(cv2.NORM_HAMMING)
    pairs=matcher.knnMatch(desc,descriptors[ids],k=2)
    back=matcher.match(descriptors[ids],desc)
    matches=[p[0] for p in pairs if len(p)==2 and p[0].distance<RULES['ratio']*p[1].distance and
             back[p[0].trainIdx].trainIdx==p[0].queryIdx]
    info['correspondences']=len(matches)
    if len(matches)<RULES['min_inliers']:return info
    observed=np.array([uv[m.queryIdx] for m in matches])
    obj=np.ascontiguousarray(xyz[[ids[m.trainIdx] for m in matches]],np.float64)
    # PnP works on undistorted, normalized rays; measure the final residual in original pixels.
    rays=cv2.fisheye.undistortPoints(observed.reshape(-1,1,2),K,D)
    cv2.setRNGSeed(317)
    ok,r,t,inl=cv2.solvePnPRansac(obj,rays,np.eye(3),None,iterationsCount=150,
            reprojectionError=RULES['reprojection_px']/max(K[0,0],K[1,1]),confidence=.999,flags=cv2.SOLVEPNP_EPNP)
    if not ok or inl is None:
        info['reason']='PnP found no consistent pose';return info
    ind=inl.ravel()
    uv_hat=cv2.fisheye.projectPoints(obj[ind].reshape(-1,1,3),r,t,K,D)[0].reshape(-1,2)
    residual=np.linalg.norm(uv_hat-observed[ind],axis=1)
    good=residual<=RULES['reprojection_px'];ind=ind[good]
    cells=np.floor(observed[ind]/[mask.shape[1]/4,mask.shape[0]/3]).astype(int)
    info.update(inliers=len(ind),grid_cells=len(np.unique(cells,axis=0)),
                reprojection_median_px=float(np.median(residual[good])) if len(ind) else None)
    if len(ind)<RULES['min_inliers']:
        info['reason']='too few reprojection inliers';return info
    if info['grid_cells']<RULES['min_cells']:
        info['reason']='insufficient image grid coverage';return info
    obj_fit=np.eye(4);obj_fit[:3,:3]=cv2.Rodrigues(r)[0];obj_fit[:3,3]=t.ravel()
    if np.any(transform(obj_fit,obj[ind])[:,2]<=0):return info
    fit=np.linalg.inv(obj_fit)@Tci
    d,a=c.errors(predicted,fit)
    vote='unknown'
    if d<=RULES['support_m'] and a<=RULES['support_deg']:vote='support'
    elif (d>=RULES['contradiction_m'] or a>=RULES['contradiction_deg']) and d<=RULES['max_shift_m'] and a<=RULES['max_turn_deg']:
        vote='contradiction'
    info.update(vote=vote,reason='independent PnP pose',delta_m=d,delta_deg=a,
                correction=(fit@np.linalg.inv(predicted)).tolist())
    return info


def combine(frames):
    labelled=[r for r in frames if r['vote']!='unknown']
    if len(labelled)<RULES['min_frames'] or len({r['vote'] for r in labelled})!=1:return 'unknown'
    # Require a consistent correction evaluated at a common physical observation anchor.
    p=c.rigid(labelled[0]['predicted'])
    ref=c.rigid(labelled[0]['correction'])@p
    for row in labelled[1:]:
        d,a=c.errors(ref,c.rigid(row['correction'])@p)
        if d>.3 or a>4:return 'unknown'
    return labelled[0]['vote']


def load_asset(asset,map_path,calibration,sensor,K,D,Tci,mask):
    """Only load map features whose observed calibration, clock and map identities agree."""
    try:
        meta=c.read_json(asset/'asset.json')
        for path,key in [(map_path,'map_sha'),(Path(str(map_path)+'.yaml'),'metadata_sha'),
                         (asset/'map_anchors.txt','map_anchors_sha'),(asset/'submaps.csv','image_clock'),
                         (asset/'features.npz','features')]:
            if c.sha(path)!=meta[key]:
                return None,'asset identity mismatch: '+key
        if (meta['sensor']!=sensor or meta['calibration']!=calibration or meta['rules']!=RULES
                or meta['mask_id']!=hashlib.sha256(mask.tobytes()).hexdigest()
                or not all(np.array_equal(m,meta[k]) for m,k in [(Tci,'Tci'),(K,'K'),(D,'D')])):
            return None,'asset sensor, rules or calibration mismatch'
        with np.load(asset/'features.npz',allow_pickle=False) as data:
            xyz,desc=data['xyz'],data['desc']
            if (xyz.shape!=(meta['count'],3) or desc.shape!=(len(xyz),32)
                    or desc.dtype!=np.uint8 or not np.isfinite(xyz).all()):
                return None,'invalid feature arrays'
            return (xyz,desc),'verified'
    except (OSError,ValueError,KeyError,TypeError,zipfile.BadZipFile) as e:
        return None,'asset unavailable: '+str(e)


def check_query_binding(medium,receipt,plan,geometry):
    binding=geometry['bindings']
    if 'bank' in plan:
        prepared=Path(plan['bank']).parent.parent
        protocol=c.read_json(prepared/'protocol.json')
        if (binding.get('protocol')!=c.sha(prepared/'protocol.json') or protocol['source']!=c.sha(medium/'replay.json')
                or binding.get('bundle')!=protocol['bundle'] or c.sha(prepared/'blind.json')!=protocol['blind']):
            return False
        sealed=c.read_json(prepared/'blind.json')
        if any(q not in sealed['queries'] for q in plan['queries']):return False
    elif binding.get('medium')!=c.sha(medium/'replay.json'):
        return False
    for q in plan['queries']:
        if q.get('reason'):continue
        for ident,path in [(q['ids'][0],q['cloud'])]+[(v['id'],v['cloud']) for v in q.get('verification',[])]:
            key='submaps/%d.pcd'%ident
            if Path(path)!=medium/key or receipt['files'].get(key)!=c.sha(path):return False
    return True


def query_images(medium,receipt,plan,mask,image_cache):
    with scoring.checked(medium,receipt,'camera.csv').open() as f:clocks=list(csv.DictReader(f))
    headers=np.array([int(r['header_ns']) for r in clocks]);sync=np.array([int(r['sync_ns']) for r in clocks])
    nodes=loops.snapshot_nodes(medium/'graph_snapshot.txt') if (medium/'graph_snapshot.txt').is_file() else None
    if nodes is None:
        import research_ncd
        scoring.checked(medium,receipt,'submaps.csv')
        stamps=dict(research_ncd.read_nodes(medium,c.read_tum(scoring.checked(medium,receipt,'raw_trajectory.tum'))))
    else:
        scoring.checked(medium,receipt,'graph_snapshot.txt')
        stamps={i:loops.easy.snapshot_ns(n[0]) for i,n in enumerate(nodes)}
    params=receipt['params'];exposure=round(params['/laserMapping/time_offset/exposure_time_init']*c.NS)
    offset=round(params['/laserMapping/time_offset/img_time_offset']*c.NS)
    times={}
    for q in plan['queries']:
        for v in q.get('verification',[]):
            ident=v['id']
            if ident not in stamps:continue
            t=stamps[ident]
            inds=np.flatnonzero(abs(sync+exposure-t)<=500)
            if len(inds)==1 and abs(sync[inds[0]]-headers[inds[0]]-offset)<=500:times[ident]=int(headers[inds[0]])
    bag=Path(params['/laserMapping/common/direct_bag_path'])
    stat=bag.stat()
    key=(str(bag.resolve()),stat.st_dev,stat.st_ino,stat.st_size,stat.st_mtime_ns,stat.st_ctime_ns,
         receipt['bag_sha256'],params['/laserMapping/common/img_topic'],tuple(sorted(times.values())),
         hashlib.sha256(mask.tobytes()).hexdigest())
    if image_cache is not None and key in image_cache:
        features=image_cache[key]
    elif not bag.is_file() or c.sha(bag)!=receipt['bag_sha256']:
        raise ValueError('query image bag missing or changed')
    else:
        obs=images(bag,params['/laserMapping/common/img_topic'],times.values())
        features={t:frame_features(im,mask) for t,im in obs.items()}
        if image_cache is not None:image_cache[key]=features
    return times,features


def check(study,asset,run,out,image_cache=None,verified_search=None):
    start=time.monotonic()
    import score_ncd_stage2 as stage
    plan,results,geometry=verified_search if verified_search is not None else stage.verified_run(run)
    times,features={},{}
    data=None;bag_sha=None;asset_reason='asset could not be evaluated';observation_reason='unavailable'
    try:
        medium,receipt=scoring.sensor_capture(study,'medium')
        bag_sha=receipt['bag_sha256']
        easy,_,_=repair.truths(study)
        K,D,Tci,mask=model(receipt['params'])
        data,asset_reason=load_asset(asset,Path(plan['map']),receipt['identity']['calibration'],
                                     c.sha(easy/'replay.json'),K,D,Tci,mask)
        if data is not None:
            if check_query_binding(medium,receipt,plan,geometry):
                times,features=query_images(medium,receipt,plan,mask,image_cache)
                observation_reason='verified' if features else 'missing bound image headers'
            else:observation_reason='query observations not bound to the same Medium capture'
    except (OSError,ValueError,KeyError,RuntimeError,cv2.error,TypeError) as error:
        observation_reason='missing or incompatible observation: '+str(error)
    valid=data is not None
    if valid:xyz,desc=data
    preparation=time.monotonic()-start
    rows=[]
    for raw,q in zip(results,plan['queries']):
        query_start=time.monotonic();places=[]
        for i,h in enumerate(raw.get('hypotheses') or []):
            if not h.get('survives'):continue
            frames=[]
            for v in q.get('verification',[]):
                t=times.get(v['id']);pred=c.rigid(h['pose'])@c.rigid(v['relative'])
                if t in features and valid:
                    uv,des=features[t]
                    try:info=pose_evidence(uv,des,xyz,desc,pred,K,D,Tci,mask)
                    except cv2.error as error:info=dict(vote='unknown',reason='visual fit unavailable: '+str(error))
                else:info=dict(vote='unknown',reason=(asset_reason if not valid else observation_reason if not features else 'missing query image'))
                frames.append(dict(info,id=v['id'],header_ns=t,predicted=pred.tolist()))
            places.append(dict(index=i,vote=combine(frames),frames=frames))
        decision=raw['decision']
        if raw['decision']=='ambiguous' and valid and features:
            decision=visual_decision(raw['complete'] and not raw.get('capacity_truncated'),[p['vote'] for p in places])
        rows.append(dict(offset_s=raw['offset_s'],geometric=raw['decision'],visual=decision,
                         visual_resolved=raw['decision']=='ambiguous' and decision=='unique',
                         asset_valid=valid,asset_reason=asset_reason,observation_valid=bool(features),observation_reason=observation_reason,places=places,verification_s=time.monotonic()-query_start))
    report=dict(geometry_receipt=c.sha(run/'receipt.json'),
        asset=c.sha(asset/'asset.json') if (asset/'asset.json').is_file() else None,bag=bag_sha,rules=RULES,results=rows,
        independent_holdout=None,preparation_s=preparation,elapsed_s=time.monotonic()-start)
    if out is not None:
        c.new_dir(out)
        c.write_json(out/'visual.json',report)
    return report


def verified_report(study,asset,run,stored,image_cache,verified_search=None):
    """Replay the frozen observations, including all competitors, before reusing their result."""
    current=check(study,asset,run,None,image_cache,verified_search)
    def evidence(report):
        def omit_timing(record,fields):
            for key in fields:
                value=record.get(key)
                if type(value) not in (float,int) or not np.isfinite(value) or value<0:
                    raise ValueError('invalid visual timing: '+key)
            return {k:v for k,v in record.items() if k not in fields}
        result=omit_timing(report,('preparation_s','elapsed_s'))
        result['results']=[omit_timing(row,('verification_s',)) for row in report['results']]
        return result
    if evidence(stored)!=evidence(current):
        raise ValueError('visual report differs from the registered asset, observations or competition: '+str(run))
    return stored


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('stage',choices=('build','check','matrix'))
    for key in ('study','capture','asset','run','out'):p.add_argument('--'+key,type=Path,required=key in ('study','out'))
    p.add_argument('--group',default='D')
    args=p.parse_args();cv2.setNumThreads(1)
    if args.stage=='build':build(args.study.resolve(),args.capture.resolve(),args.group,args.out.resolve())
    elif args.stage=='matrix':
        import ncd_budget_score as budget
        cache={}
        for seconds in (30,240):
            for mode in budget.MODES:
                name='%s-%s-%d'%(args.group,mode,seconds)
                dest=args.out.resolve()/name
                if dest.exists():
                    verified_report(args.study.resolve(),args.asset.resolve(),args.run.resolve()/name,
                                    c.read_json(dest/'visual.json'),cache)
                else:check(args.study.resolve(),args.asset.resolve(),args.run.resolve()/name,dest,cache)
    else:check(args.study.resolve(),args.asset.resolve(),args.run.resolve(),args.out.resolve())
