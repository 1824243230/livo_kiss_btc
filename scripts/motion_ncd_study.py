"""Build sensor-only query plans and run the traced NCD matcher."""
import argparse
import csv
from collections import Counter
from contextvars import ContextVar
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

import accuracy_ncd as study
import research_ncd as old
import ncd_common as c


# Scoring can pin earlier successful attempts even after later independent retries.
selected_attempts=ContextVar('ncd_accuracy_selected_attempts',default={})


def coverage(trace):
    return dict(Counter(r['result'] for r in trace))


def decision(complete, survives, missing=None):
    if not complete:return 'incomplete'
    if missing or None in survives:return 'insufficient'
    return {0:'rejected',1:'unique'}.get(sum(survives),'ambiguous')


def controls(positive, negative_accepted, ambiguous, real=None):
    return dict(synthetic='PASS' if positive and ambiguous and not negative_accepted else 'FAIL',
                real='INSUFFICIENT' if real is None else ('PASS' if real else 'FAIL'))


def far_anchor(nodes, poses, first, reserved):
    start=poses[nodes[first][1]]
    last=start
    distance=0.
    for i in range(first+1,len(nodes)):
        pose=poses[nodes[i][1]]
        distance+=np.linalg.norm(pose[:3,3]-last[:3,3])
        last=pose
        rotation=c.errors(start,pose)[1]
        if i>first+2 and i not in reserved and (distance>=5. or rotation>=20.):return i
    return None


def work_plan(folder, files, manifest, offsets, imu, params):
    track=c.read_tum(old.verified_file(folder,files,'raw_trajectory.tum'))
    old.verified_file(folder,files,'submaps.csv')
    nodes=old.read_nodes(folder,track)
    poses={t:track.at(t) for _,t in nodes}
    plans=old.motion_plan(nodes,c.ns(manifest['sequences']['medium']['begin']),offsets)
    used={i for q in plans for i in q.get('ids',[])}
    for q in plans:
        if 'reason' in q:continue
        ids,times=q['ids'],q['stamps_ns']
        anchor=poses[times[0]]
        index=far_anchor(nodes,poses,ids[0],used)
        q['far_id']=index
        verifiers=ids[1:].copy()
        if index is not None:
            verifiers.append(index)
            used.add(index)
        q['gravity']=old.query_gravity(times[0],track,*imu)
        q['cloud']=str(old.verified_file(folder,files,'submaps/%d.pcd'%ids[0]))
        q['verification']=[]
        for i in verifiers:
            t=nodes[i][1]
            cloud=old.verified_file(folder,files,'submaps/%d.pcd'%i)
            q['verification'].append(dict(id=i,cloud=str(cloud),relative=(np.linalg.inv(anchor)@poses[t]).tolist(),
                                          wait_seconds=(t-times[0])/c.NS))
    return dict(parameters=params,queries=plans)


def run_worker(out,plan,label,bindings):
    folder=study.attempt_dir(out,label)
    worker=study.BIN/'ncd_motion_match'
    path=folder/'queries.json'
    c.write_json(path,plan)
    receipt=dict(label=label,complete=False,bindings=bindings,plan=c.sha(path),binary=c.sha(worker),
                 library=c.sha(study.ROOT/'devel/lib/liblocalization.so'))
    c.write_json(folder/'receipt.json',receipt)
    raw=folder/'results.yaml'
    with (folder/'worker.log').open('w') as log:
        subprocess.run([str(worker),str(path),str(raw)],stdout=log,stderr=subprocess.STDOUT,check=True)
    rows=yaml.safe_load(raw.read_text())
    receipt['worker_source']=c.sha(study.PACKAGE/'tools/ncd/ncd_motion_match.cpp')
    receipt['threads']=plan['parameters']['threads']
    if [r['offset_s'] for r in rows]!=[q['offset_s'] for q in plan['queries']]:
        raise ValueError('worker did not return all planned offsets')
    receipt.update(complete=True,results=c.sha(raw))
    c.write_json(folder/'receipt.json',receipt)
    print(label,folder,flush=True)
    return folder


def select_capture(out, case):
    matches=[]
    selected=selected_attempts.get().get(case)
    for path in sorted(out.glob(case+'-*/replay.json')):
        if selected and path.parent.name!=selected:continue
        r=c.read_json(path)
        if r.get('complete') and r['case']==case:matches.append((path.parent,r))
    if len(matches)!=1:raise ValueError('expected one completed capture of '+case)
    return matches[0]


def require_sensor_map(folder, receipt):
    if receipt.get('case') == 'stage2_loop':
        if not receipt.get('complete') or receipt.get('group') not in ('weighted','original','similarity_060','nearest','combined','D'):
            raise ValueError('unrecognized sensor map')
        prior=Path(receipt['map'])
        if receipt['metadata']!=str(prior)+'.yaml':raise ValueError('mismatched map metadata')
        required={str(prior),str(prior)+'.yaml',str(folder/'index-input.json'),str(folder/'descriptors.bin'),receipt['graph_receipt']}
        if not required.issubset(receipt['bindings']):raise ValueError('incomplete sensor map binding')
        for path,digest in receipt['bindings'].items():
            if c.sha(path)!=digest:raise ValueError('changed sensor map dependency '+path)
        graph_receipt=Path(receipt['graph_receipt'])
        source=c.read_json(graph_receipt)
        group=receipt['group']
        if group=='weighted':
            if (source.get('case')!='weighted' or not source.get('complete') or prior!=graph_receipt.parent/'optimized_map.pcd'
                    or source['files']['optimized_map.pcd']!=receipt['bindings'][str(prior)]):
                raise ValueError('map is not the sealed sensor export')
            capture=graph_receipt.parent
            base=source
            anchors=capture/'optimized_trajectory.tum'
        else:
            expected=graph_receipt.parent/group/'optimized_map.pcd'
            if (group not in source.get('groups',{}) or prior!=expected
                    or source['files'][group+'/optimized_map.pcd']!=receipt['bindings'][str(prior)]
                    or source['source_hash']!=receipt['bindings'].get(str(Path(source['source'])/'replay.json'))):
                raise ValueError('map is not the sealed sensor graph export')
            capture=Path(source['source'])
            base=c.read_json(capture/'replay.json')
            anchors=graph_receipt.parent/group/'map_anchors.txt'
        if (base.get('case')!='weighted' or base['identity']['calibration']!=receipt['calibration'] or
                str(anchors) not in receipt['bindings'] or str(capture/'state.csv') not in receipt['bindings']):
            raise ValueError('unbound map anchors or calibration')
        origin=c.read_tum(old.verified_file(capture,base['files'],'raw_trajectory.tum'))
        roster=old.read_nodes(capture,origin)
        track=c.read_tum(anchors)
        with old.verified_file(capture,base['files'],'state.csv').open() as stream:
            states=list(csv.DictReader(stream))
        stamps=np.asarray([c.ns(r['stamp']) for r in states])
        index=c.read_json(folder/'index-input.json')
        if set(index)!={'nodes'}:raise ValueError('unexpected descriptor input')
        nodes=index['nodes']
        if len(nodes)!=len(roster):raise ValueError('incomplete descriptor anchors')
        if not nodes or set(receipt['cloud_hashes'])!={n['cloud'] for n in nodes}:raise ValueError('incomplete submap roster')
        for node,(i,t) in zip(nodes,roster):
            key='submaps/%d.pcd'%i
            path=str(capture/key)
            pose=track.at(t) if group=='weighted' else track.poses[i]
            j=int(np.argmin(abs(stamps-t)))
            gravity=origin.at(t)[:3,:3].T@np.array([float(states[j][k]) for k in ('gx','gy','gz')])
            if (set(node)!={'id','pose','gravity','cloud'} or node['id']!=i or node['cloud']!=path or
                    abs(stamps[j]-t)>1000 or not np.allclose(node['gravity'],gravity,rtol=0,atol=1e-9) or
                    pose is None or not np.allclose(pose,node['pose'],rtol=0,atol=1e-9) or
                    receipt['cloud_hashes'].get(path)!=base['files'][key] or c.sha(path)!=base['files'][key]):
                raise ValueError('descriptor inputs differ from frozen sensor submap '+str(i))
        c.map_identity(prior,receipt['calibration'])
        return prior
    if receipt.get('case') not in ('original_graph','shift_graph','weighted') or not receipt.get('complete'):
        raise ValueError('matching requires a sealed sensor-only map replay')
    prior=old.verified_file(folder,receipt['files'],'optimized_map.pcd')
    c.map_identity(prior,receipt['identity']['calibration'],receipt['map'])
    return prior


def batches(out,use_candidate,strategies):
    protocol=study.read_protocol(out)
    for name,d in protocol['dependencies'].items():
        if c.sha(Path(name))!=d: raise ValueError('modified frozen reference: '+name)
    run=Path(protocol['run']);archive=Path(protocol['study'])
    manifest=study.baseline.load_manifest(run)
    for name in ('medium','easy'):
        path=manifest['sequences'][name]['bag']
        if c.sha(path)!=manifest['files'][path]:
            raise ValueError('changed sensor bag: '+name)
    old_match=c.read_json(archive/'match-bound.json')
    old_search=archive/old_match['attempt']
    master=c.read_json(old.verified_file(old_search,{'queries.json':old_match['plan']},'queries.json'))
    old_rows=yaml.safe_load(old.verified_file(old_search,{'results.yaml':old_match['results']},'results.yaml').read_text())
    if use_candidate:
        medium,cap=select_capture(out,'medium')
        map_dir,mapping=select_capture(out,'weighted')
        study.check_pair(mapping['identity'],cap['identity'])
        study.compare_parameters(mapping['params'],cap['params'],('evaluation/output_dir','common/direct_bag_path',
                                                                  'evaluation/loop_weight'))
        for row,name,case in ((cap,'medium','medium'),(mapping,'easy','weighted')):
            if row['case']!=case or row['sequence']!=name or row['bag_sha256']!=manifest['files'][manifest['sequences'][name]['bag']]:
                raise ValueError('unexpected replay bag or case')
            if row['protocol']!=c.sha(out/'protocol.json') or row['identity']!=study.identity(row['case']):
                raise ValueError('unexpected replay identity')
        prior=require_sensor_map(map_dir,mapping)
        calibration=mapping['identity']['calibration']
        prefix='candidate'
        map_source=map_dir
    else:
        medium=archive/'medium';cap=old.checked_capture(medium)
        prior,identity=study.baseline.frozen_map(run,manifest)
        if (identity!=c.read_json(archive/'protocol.json')['map'] or
                c.sha(archive/'protocol.json')!=old_match['protocol'] or c.sha(medium/'replay.json')!=old_match['replay']):
            raise ValueError('changed archived matching inputs')
        calibration=manifest['profile']['id']
        prefix='original'
        map_source=run/'on'
    files=cap['files']
    imu=old.read_imu(manifest)
    plan=work_plan(medium,files,manifest,[*old.OFFSETS,protocol['rules']['real_control_offset_s']],imu,master['parameters'])
    plan.update(map=str(prior),calibration_id=calibration)
    bindings=dict(protocol=c.sha(out/'protocol.json'),map_source=str(map_source),medium_source=str(medium),
                  map=c.sha(prior),metadata=c.sha(Path(str(prior)+'.yaml')),replay=c.sha(medium/'replay.json'),
                  medium_clouds={str(p):c.sha(p) for q in plan['queries'] if 'cloud' in q
                         for p in [Path(q['cloud']),*[Path(v['cloud']) for v in q['verification']]]})
    for strategy in strategies:
        batch=dict(plan,parameters=dict(plan['parameters']),strategy='round_robin' if strategy=='slow' else strategy)
        if strategy=='slow':batch['parameters']['match_timeout']=protocol['rules']['slow_budget']
        if strategy=='recheck':
            if use_candidate:raise ValueError('archived pose belongs to original map')
            row=dict(next(q for q in plan['queries'] if q['offset_s']==155))
            row['archived_pose']=next(q for q in old_rows if q['offset_s']==155)['candidate']['pose']
            batch['queries']=[row]
        run_worker(out,batch,prefix+'-'+strategy,bindings)


def sampled_room(seed, layout_seed=None):
    """Independent uniform samples of a fixed continuous scene with unequal columns."""
    rng=np.random.default_rng(seed)
    surfaces=[]
    def face(origin, u, v, count):
        xy=rng.uniform(size=(count,2))
        surfaces.append(np.array(origin)+xy[:,:1]*np.array(u)+xy[:,1:]*np.array(v))
    face([0,0,0], [13,0,0], [0,10,0], 20000)
    face([0,0,0], [13,0,0], [0,0,4.2], 8500)
    face([0,0,0], [0,10,0], [0,0,4.2], 7000)
    layout=np.random.default_rng(layout_seed) if layout_seed is not None else None
    for i,(x,y) in enumerate([(1.6,2.1),(2.3,5.4),(1.9,8.5),(4.8,1.7),(5.3,4.8),
                              (5.1,7.6),(8.7,2.4),(8.6,5.1),(9.1,8.3)]):
        if layout is not None:
            x,y=np.array([x,y])+layout.uniform(-.7,.7,2)
        width=.57+.035*(i%3)
        height=1.3+.19*i
        for dx,dy,span in [(0,0,[width,0,0]),(0,width,[width,0,0]),
                           (0,0,[0,width,0]),(width,0,[0,width,0])]:
            face([x+dx,y+dy,0],span,[0,0,height],int(width*height*350))
    points=np.concatenate(surfaces)
    return points+rng.normal(0,.003,points.shape)


def synthetic_batch(out, held_out=True):
    sys.path.insert(0,str(study.PACKAGE/'tests'))
    from generate_localization_fixtures import write_cloud
    from scipy.spatial.transform import Rotation
    folder=study.attempt_dir(out,'heldout-controls' if held_out else 'component-controls')
    layout=8471 if held_out else None
    map_seed,scan_seed=(2431,8274) if held_out else (7193,4083)
    data=folder/'fixtures'
    data.mkdir()
    reference=np.eye(4)
    reference[:3,:3]=Rotation.from_euler('z',.37 if held_out else -.31).as_matrix()
    reference[:3,3]=[4.1,1.7,.82] if held_out else [3.4,2.1,.63]
    map_points=sampled_room(map_seed,layout)
    for name,points in [('btc_observable',map_points),
                        ('rich_repeated_rooms',np.concatenate([map_points,map_points+[30.,0.,0.]]))]:
        path=data/(name+'.pcd')
        write_cloud(path,list(map(tuple,points)))
        Path(str(path)+'.yaml').write_text('units: m\nframe_id: map\nversion: independent-v1\n'
                                           'calibration_id: validation\ngravity: [0, 0, -9.81]\n')
    row=dict(offset_s=0,gravity=[0.,0.,-1.],verification=[])
    for i,dx in enumerate([0.,.4,1.1,5.1]):
        relative=np.eye(4)
        relative[0,3]=dx
        pose=reference@relative
        observation=(sampled_room(scan_seed+i,layout)-pose[:3,3])@pose[:3,:3]
        path=folder/('scan%d.pcd'%i)
        write_cloud(path,list(map(tuple,observation)))
        if i==0:row['cloud']=str(path)
        else:row['verification'].append(dict(id=i,cloud=str(path),relative=relative.tolist()))
    labels=dict(T_map_query=reference.tolist(),map_seed=map_seed,layout_seed=layout,query_seeds=list(range(scan_seed,scan_seed+4)))
    c.write_json(data/'labels.json',labels)
    cfg=yaml.safe_load((study.PACKAGE/'config/localization.yaml').read_text())['localization']
    result={}
    for name in ('btc_observable','rich_repeated_rooms'):
        plan=dict(calibration_id='validation',parameters=cfg,queries=[row],strategy='round_robin',
                  map=str(data/(name+'.pcd')))
        bindings=dict(kind='synthetic',labels=c.sha(data/'labels.json'),map=c.sha(plan['map']),
                      metadata=c.sha(str(plan['map'])+'.yaml'),
                      clouds={str(p):c.sha(p) for p in folder.glob('scan*.pcd')})
        dest=run_worker(folder,plan,name,bindings)
        test=yaml.safe_load((dest/'results.yaml').read_text())[0]
        err=c.errors(reference,np.array(test['selected_pose'])) if test['decision']=='unique' else None
        result[name]=dict(decision=test['decision'],error=err,folder=dest.name)
    pos=result['btc_observable']['error']; neg=result['rich_repeated_rooms']['decision']
    result['control']=controls(pos is not None and pos[0]<=.5 and pos[1]<=5, neg=='unique',neg=='ambiguous')
    c.write_json(folder/'control.json',result)
    print(result,flush=True)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--candidate',action='store_true')
    p.add_argument('strategies',nargs='+',choices=['original','round_robin','slow','recheck','controls'])
    args=p.parse_args()
    root=args.output.resolve()
    if 'controls' in args.strategies: synthetic_batch(root)
    schedules=[s for s in args.strategies if s!='controls']
    if schedules:batches(root,args.candidate,schedules)
