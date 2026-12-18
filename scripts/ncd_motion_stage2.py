"""Freeze sensor-only polar search, long-baseline challenges, and timed cache comparisons."""
import argparse
import os
import platform
from pathlib import Path
import subprocess
import time

import numpy as np
import yaml

import accuracy_ncd as a
import motion_ncd_study as old_motion
import ncd_btc_study as btc
import ncd_common as c
import ncd_loop_study as loops
import research_ncd as research
import score_accuracy_ncd as score

OFFSETS=(20,65,110,155)
CONTROL=85  # Fixed before inspecting retrieval; the previously inspected 40 s is a regression.
FIELDS={'offset_s','ids','stamps_ns','far_id','gravity','cloud','verification','reason'}


def assert_blind_row(row):
    if set(row)-FIELDS:
        raise ValueError('unrecognized input to blind search')
    fields={'id','cloud','relative','wait_seconds','travel_m','turn_deg'}
    if any(set(v)-fields for v in row.get('verification',[])):
        raise ValueError('unrecognized observation in blind search')


def budget_summary(retrieval, search, observation_time, verification, budget):
    compute=retrieval+search
    return dict(search_seconds=compute,overrun_seconds=max(0.,compute-budget),within_budget=compute<=budget,
                earliest_decision_seconds=max(compute,observation_time)+verification)


def long_anchor(times,poses,first,after,reserved,min_distance,max_wait):
    distance=0.
    for i in range(first+1,len(times)):
        wait=(times[i]-times[first])/c.NS
        if wait>max_wait: break
        distance+=np.linalg.norm(poses[i][:3,3]-poses[i-1][:3,3])
        if i>after and i not in reserved and distance>=min_distance:
            return i,float(distance),c.errors(poses[first],poses[i])[1]
    return None


def add_checks(plan,folder,files):
    track=c.read_tum(research.verified_file(folder,files,'raw_trajectory.tum'))
    nodes=research.read_nodes(folder,track); times=[t for _,t in nodes]
    poses=[track.at(t) for t in times]
    reserved={i for q in plan['queries'] for i in q.get('ids',[])}
    reserved.update(v['id'] for q in plan['queries'] for v in q.get('verification',[]))
    for q in plan['queries']:
        if q.get('reason') or len(q['verification'])!=3:continue
        first=q['ids'][0]
        found=long_anchor(times,poses,first,q['verification'][-1]['id'],reserved,15.,20.)
        if found:
            i,d,ang=found;reserved.add(i)
            path=research.verified_file(folder,files,'submaps/%d.pcd'%i)
            q['verification'].append(dict(id=i,cloud=str(path),relative=(np.linalg.inv(poses[first])@poses[i]).tolist(),
                                          wait_seconds=(times[i]-times[first])/c.NS,travel_m=d,turn_deg=ang))


def map_bundle(study,graph,selection,out):
    _,source,receipt=btc.frozen_capture(study)
    if selection=='weighted':
        prior=old_motion.require_sensor_map(source,receipt)
        trajectory=c.read_tum(score.checked(source,receipt,'optimized_trajectory.tum'))
        graph_receipt=source/'replay.json'
        anchors_path=source/'optimized_trajectory.tum'
    else:
        expected=loops.FACTORIAL if selection=='D' else loops.GROUPS
        if selection not in expected:raise ValueError('unsupported sensor map type')
        graph_receipt=graph/'capture.json'
        seal=c.read_json(graph_receipt)
        if seal['source_hash']!=c.sha(source/'replay.json') or list(expected[selection])!=seal['groups'][selection]:
            raise ValueError('unbound graph replay')
        prior=research.verified_file(graph,seal['files'],selection+'/optimized_map.pcd')
        research.verified_file(graph,seal['files'],selection+'/optimized_map.pcd.yaml')
        anchors_path=research.verified_file(graph,seal['files'],selection+'/map_anchors.txt')
        trajectory=c.read_tum(anchors_path)
    raw=c.read_tum(score.checked(source,receipt,'raw_trajectory.tum'))
    states=btc.csv_rows(score.checked(source,receipt,'state.csv'))
    stamps=np.array([c.ns(row['stamp']) for row in states])
    nodes=[]
    for i,t in research.read_nodes(source,raw):
        j=np.argmin(np.abs(stamps-t))
        if abs(stamps[j]-t)>1000:raise ValueError('missing local anchor gravity')
        g=np.array([float(states[j][k]) for k in ('gx','gy','gz')])
        cloud=score.checked(source,receipt,'submaps/%d.pcd'%i)
        if selection=='weighted':
            pose=trajectory.at(t)
        else:
            if len(trajectory.times)<=i or abs(int(trajectory.times[i])-t)>1000:
                raise ValueError('optimized anchor identity mismatch')
            pose=trajectory.poses[i]
        if pose is None:raise ValueError('missing map anchor')
        nodes.append(dict(id=i,cloud=str(cloud),pose=pose.tolist(),gravity=(raw.at(t)[:3,:3].T@g).tolist()))
    out.mkdir()
    c.write_json(out/'index-input.json',dict(nodes=nodes))
    start=time.monotonic()
    worker=a.BIN/'ncd_motion_match'
    subprocess.run([str(worker),'--index',str(out/'index-input.json'),str(out/'descriptors.bin')],check=True)
    c.write_json(out/'bundle.json',dict(case='stage2_loop',complete=True,group=selection,
        map=str(prior),metadata=str(prior)+'.yaml',index_prepare_seconds=time.monotonic()-start,
        calibration=receipt['identity']['calibration'],graph_receipt=str(graph_receipt),
        bindings={str(p):c.sha(p) for p in (prior,Path(str(prior)+'.yaml'),anchors_path,graph_receipt,
                  source/'replay.json',source/'state.csv',out/'index-input.json',out/'descriptors.bin')},
        cloud_hashes={n['cloud']:receipt['files']['submaps/%d.pcd'%n['id']] for n in nodes}))
    return prior


def prepare(study,graphs,out,selection):
    protocol,_,_=btc.frozen_capture(study)
    med,cap=score.sensor_capture(study,'medium')
    m=c.read_json(Path(protocol['run'])/'manifest.json')
    c.new_dir(out)
    prior=map_bundle(study,graphs,selection,out/'map')
    seal=c.read_json(out/'map/bundle.json')
    old_motion.require_sensor_map(out/'map',seal)
    a.check_pair(dict(calibration=seal['calibration'],frontend='joint'),cap['identity'])
    original_folder=score.batch_folder(study,'candidate-round_robin','receipt.json')
    old_plan=c.read_json(research.verified_file(original_folder,{'queries.json':c.read_json(original_folder/'receipt.json')['plan']},'queries.json'))
    offsets=[*OFFSETS,40,CONTROL]
    sources=old_motion.work_plan(med,cap['files'],m,offsets,research.read_imu(m),old_plan['parameters'])
    add_checks(sources,med,cap['files'])
    for q in sources['queries']:assert_blind_row(q)
    plan=dict(sources,map=str(prior),bank=str(out/'map/descriptors.bin'),calibration_id=seal['calibration'],strategy='polar')
    c.write_json(out/'blind.json',plan)
    bindings={path:cap['files'][str(Path(path).relative_to(med))]
              for q in plan['queries'] if 'cloud' in q for path in [q['cloud']]+[v['cloud'] for v in q['verification']]}
    c.write_json(out/'protocol.json',dict(blind=c.sha(out/'blind.json'),bundle=c.sha(out/'map/bundle.json'),
                 source=c.sha(med/'replay.json'),query_files=bindings,official=list(OFFSETS),
                 positive=CONTROL,regression=40,travel_m=15.,max_wait_s=20.))


def run_batch(prepared,cache,out,timeout=30.,offsets=None,reuse_refinement=True,residual_cache=False,prune_impossible=False):
    seal=c.read_json(prepared/'protocol.json')
    plan=c.read_json(research.verified_file(prepared,{'blind.json':seal['blind']},'blind.json'))
    bundle=c.read_json(research.verified_file(prepared/'map',{'bundle.json':seal['bundle']},'bundle.json'))
    prior=old_motion.require_sensor_map(prepared/'map',bundle)
    if str(prior)!=plan['map'] or plan['bank']!=str(prepared/'map/descriptors.bin'):
        raise ValueError('mixed descriptor bank and map')
    if offsets is not None:
        requested=set(offsets)
        plan['queries']=[q for q in plan['queries'] if q['offset_s'] in requested]
        if len(requested)!=len(plan['queries']): raise ValueError('missing requested offset')
    for q in plan['queries']:
        assert_blind_row(q)
        if q.get('reason'):continue
        for path in [q['cloud']]+[v['cloud'] for v in q['verification']]:
            if c.sha(path)!=seal['query_files'][path]:raise ValueError('changed query cloud')
    if residual_cache: plan['residual_cache']=True
    if prune_impossible: plan['prune_impossible']=True
    plan['reuse_refinement']=reuse_refinement
    plan['cache']=cache;plan['parameters']['match_timeout']=timeout
    execute(out,plan,{'protocol':c.sha(prepared/'protocol.json'),'bundle':seal['bundle']})


def execute(out,plan,bindings):
    c.new_dir(out)
    worker=a.BIN/'ncd_motion_match'
    file=out/'plan.json';c.write_json(file,plan)
    sources=(worker,a.ROOT/'devel/lib/liblocalization.so',a.ROOT/'.deps/install/lib/libkiss_matcher_core.a',
             a.PACKAGE/'tools/ncd/ncd_motion_match.cpp',a.PACKAGE/'tools/ncd/ncd_polar.h',
             a.PACKAGE/'src/localization/kiss_relocalizer.cpp',Path(__file__).resolve())
    receipt=dict(plan=c.sha(file),bindings=bindings,complete=False,
                 hardware=dict(machine=platform.machine(),host=platform.node(),cpus=sorted(os.sched_getaffinity(0)),
                               threads=plan['parameters']['threads']),
                 software={str(p):c.sha(p) for p in sources})
    c.write_json(out/'receipt.json',receipt)
    with (out/'worker.log').open('w') as log:
        subprocess.run([str(worker),str(file),str(out/'results.yaml')],stdout=log,stderr=subprocess.STDOUT,check=True)
    vals=yaml.safe_load((out/'results.yaml').read_text())
    if [v['offset_s'] for v in vals]!=[q['offset_s'] for q in plan['queries']]:raise ValueError('incomplete offset roster')
    c.write_json(out/'receipt.json',dict(receipt,complete=True,results=c.sha(out/'results.yaml')))


def challenge(study,out):
    protocol=a.read_protocol(study)
    folder=score.batch_folder(study,'original-recheck','receipt.json')
    origin,plan,_=score.verified_batch(study,'original-recheck',protocol,False,folder/'receipt.json')
    med=Path(protocol['study'])/'medium';receipt=research.checked_capture(med)
    add_checks(plan,med,receipt['files'])
    plan.update(strategy='recheck_long',cache='off')
    execute(out,plan,{'original':c.sha(folder/'receipt.json'),'medium':c.sha(med/'replay.json'),
                      'map':c.sha(plan['map'])})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=('prepare','run','challenge'))
    parser.add_argument('--study',type=Path,required=True);parser.add_argument('--graphs',type=Path)
    parser.add_argument('--map',default='weighted');parser.add_argument('--prepared',type=Path)
    parser.add_argument('--cache',choices=('off','cold','warm'),default='off')
    parser.add_argument('--timeout',type=float,default=30.);parser.add_argument('--offsets',type=int,nargs='+')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--residual-cache',action='store_true')
    parser.add_argument('--prune-impossible',action='store_true')
    parser.add_argument('--independent-refinement',action='store_true',help='prepare GICP separately for each candidate')
    args=parser.parse_args()
    if args.stage=='prepare':prepare(args.study.resolve(),args.graphs.resolve(),args.output.resolve(),args.map)
    elif args.stage=='run':run_batch(args.prepared.resolve(),args.cache,args.output.resolve(),args.timeout,args.offsets,not args.independent_refinement,args.residual_cache,args.prune_impossible)
    else:challenge(args.study.resolve(),args.output.resolve())
