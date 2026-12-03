"""Run four sensor-only loop proposal strategies on one frozen NCD graph."""
import argparse
import csv
from bisect import bisect_left
from pathlib import Path
import subprocess

import numpy as np
import yaml

import accuracy_ncd as a
import ncd_btc_study as btc
import ncd_common as c
import ncd_easy as easy
import score_accuracy_ncd as scorer

GROUPS={'original':('original',),'similarity_060':('similarity_060',),
        'nearest':('nearest',),'combined':('similarity_060','nearest')}
FACTORIAL={'A':('similarity_060','nearest'),'B':('refit2','nearest'),
           'C':('similarity_060','cloud_nearest'),'D':('refit2','cloud_nearest'),
           'B0':('seed2','nearest'),'B1':('refit1','nearest'),'D1':('refit1','cloud_nearest')}
POSE=('tx','ty','tz','qx','qy','qz','qw')


def merge_measurements(streams):
    edges={}
    for name,(queries,information) in streams.items():
        for row in queries:
            if not int(row['geometry']): continue
            key=int(row['id']),int(row['target'])
            if key not in information or len(information[key])!=36:
                raise ValueError('accepted geometry lacks measured information')
            if key in edges:
                edges[key]['sources'].append(name)
                continue
            edges[key]=dict(sources=[name],pose=[float(row[k]) for k in POSE],information=information[key])
    return edges


def snapshot_nodes(path):
    with path.open() as f:
        count=int(next(f).split()[0])
        return [list(map(float,next(f).split())) for _ in range(count)]


def write_anchor_table(folder, source, receipt):
    """Bind the exported map's anchor IDs to the original sensor-only capture."""
    anchors=snapshot_nodes(scorer.checked(source,receipt,'graph_snapshot.txt'))
    with scorer.checked(source,receipt,'submaps.csv').open() as stream:
        old=list(csv.DictReader(stream))
    opt=(folder/'map_anchors.txt').read_text().splitlines()
    if len(opt)!=len(anchors):
        raise ValueError('optimized and raw graph identities differ')
    by_id={}
    for row in old:
        ident=int(row['id'])
        if not 0<=ident<len(anchors):
            raise ValueError('unknown legacy anchor ID')
        by_id[ident]=row if ident not in by_id else None
    params=receipt['params']
    offset=round(params['/laserMapping/time_offset/img_time_offset']*c.NS)
    exposure=round(params['/laserMapping/time_offset/exposure_time_init']*c.NS)
    camera=[]
    if 'camera.csv' in receipt['files']:
        with scorer.checked(source,receipt,'camera.csv').open() as stream:
            camera=sorted((int(r['sync_ns'])+exposure,int(r['header_ns'])) for r in csv.DictReader(stream))
    complete=c.read_json(scorer.checked(source,receipt,'backend_summary.json'))
    all_complete=btc.complete_legacy_roster(old,complete,len(anchors))
    fields=['id','timestamp','raw_x','raw_y','raw_z','optimized_x','optimized_y','optimized_z',
            'stamp_schema','stamp_ns','stamp_source','header_ns','correction_ns','clock_domain','cloud_complete','stamp_issue']
    with (folder/'submaps.csv').open('w') as stream:
        out=csv.writer(stream,lineterminator='\n')
        out.writerow(fields)
        for i,(node,line) in enumerate(zip(anchors,opt)):
            opt_node=line.split()
            row=by_id.get(i)
            if row is None:
                # Snapshot time only locates the unresolved ID within the fixed roster.
                row=dict(id=i,timestamp='%.12g'%node[0],raw_x=node[1],raw_y=node[2],raw_z=node[3],
                         stamp_issue='missing or duplicate legacy row',cloud_complete='')
            if abs(float(opt_node[0])-node[0])>1e-6:
                raise ValueError('exported anchor identity differs')
            try:
                if row.get('stamp_issue'): raise ValueError(row['stamp_issue'])
                stamp,kind=easy.precise_anchor(row,node)
                header=row.get('header_ns',''); correction=row.get('correction_ns','')
                if kind=='cam0_header' and int(correction)!=offset+exposure:
                    raise ValueError('cam0 anchor contradicts configured correction')
                if 'camera.csv' in receipt['files']:
                    left=bisect_left(camera,(stamp-500,-1))
                    right=bisect_left(camera,(stamp+501,-1))
                    if right==left+1:
                        sync,raw=camera[left]
                        if kind=='cam0_header' and (int(header)!=raw or int(correction)!=offset+exposure):
                            raise ValueError('recorded cam0 header or correction contradicts sensor receipt')
                        if abs(raw+offset+exposure-sync)>500:
                            raise ValueError('camera trace contradicts configured correction')
                        kind,header,correction='cam0_header',raw,offset+exposure
                        stamp=header+correction
                    elif kind=='cam0_header':
                        raise ValueError('cam0 anchor lacks a unique sensor receipt')
            except (KeyError,ValueError,TypeError) as error:
                stamp,kind,header,correction='','unverified','',''
                issue=str(error)
            else:
                issue=''
            out.writerow([i,row['timestamp'],*[row['raw_'+axis] for axis in 'xyz'],*opt_node[1:4],
                          2,stamp,kind,header,correction,'imu',
                          row.get('cloud_complete','1' if all_complete else ''),issue])


def run(cmd,log):
    with log.open('w') as stream:
        subprocess.run([str(arg) for arg in cmd],stdout=stream,stderr=subprocess.STDOUT,check=True)


def graph_capture(root, repeat, dest,factorial=False):
    _, source, old=btc.frozen_capture(root)
    rec=c.read_json(repeat/'stage2_capture.json')
    if not rec['complete'] or rec['case']!='weighted' or rec['source']!=c.sha(source/'replay.json'):
        raise ValueError('marginals must come from a completed matching replay')
    data=scorer.checked(repeat,rec,'constraint_observations.csv')
    original_nodes=snapshot_nodes(scorer.checked(source,old,'graph_snapshot.txt'))
    new_nodes=snapshot_nodes(scorer.checked(repeat,rec,'graph_snapshot.txt'))
    # Point identity and raw trajectory establish which original state each covariance belongs to.
    if len(original_nodes)!=len(new_nodes) or not np.array_equal(original_nodes,new_nodes):
        raise ValueError('repeat changed the frozen raw anchor states')
    for i in range(len(original_nodes)):
        key='submaps/%d.pcd'%i
        scorer.checked(source,old,key)
        if c.sha(scorer.checked(repeat,rec,key))!=old['files'][key]:
            raise ValueError('repeat changed frozen submap '+str(i))
    scorer.checked(source,old,'raw_trajectory.tum')
    if c.sha(scorer.checked(repeat,rec,'raw_trajectory.tum'))!=old['files']['raw_trajectory.tum']:
        raise ValueError('repeat changed the frozen frontend trajectory')
    c.new_dir(dest)
    frame={float(r['stamp']):r for r in btc.csv_rows(data)}
    with (dest/'marginals.txt').open('w') as output:
        for i,node in enumerate(original_nodes):
            r=frame[node[0]]
            print(i,repr(node[0]),*(r['cov%d%d'%(j,k)] for j in range(6) for k in range(6)),file=output)
    prefix='/laserMapping/loop_closure/'
    p=old['params']
    plan={k:p[prefix+k] for k in ('min_btc_score','exclusion_seconds','radius','min_overlap',
                                   'max_rmse','min_eigen_ratio','min_triangles')}
    plan.update(config=p[prefix+'btc_config'],nodes=[dict(id=i,stamp=row[0],cloud=str(source/'submaps'/('%d.pcd'%i)))
                                                    for i,row in enumerate(original_nodes)])
    plan['nodes']=btc.bound_nodes(source,old,plan['nodes'])
    inputs={}
    groups=FACTORIAL if factorial else GROUPS
    for name in dict.fromkeys(stream for streams in groups.values() for stream in streams):
        variant=dict(plan,similarity=.70 if name=='original' else .60)
        if name in ('refit2','refit1','seed2'):
            variant.update(weak_budget=1 if name=='refit1' else 2,refit_consensus=name!='seed2')
        if name=='cloud_nearest':
            variant['independent_nearest']=True
            variant['nodes']=[dict(row,raw_xyz=n[1:4],raw_quat=n[4:8]) for row,n in zip(plan['nodes'],original_nodes)]
        elif name=='nearest':
            variant['nodes']=[dict(row,raw_xyz=s[1:4]) for row,s in zip(plan['nodes'],original_nodes)]
        file=dest/(name+'.json');c.write_json(file,variant)
        work=dest/('measured-'+name)
        run([btc.BINARY,file,work]+(['nearest'] if name in ('nearest','cloud_nearest') else []),dest/(name+'.log'))
        info={}
        for line in (work/'measurements.txt').read_text().splitlines():
            source_id,target,*values=line.split()
            info[int(source_id),int(target)]=[float(v) for v in values]
        inputs[name]=btc.csv_rows(work/'ranked.csv'),info
    metadata=yaml.safe_load(scorer.checked(source,old,'optimized_map.pcd.yaml').read_text())
    graph_worker=a.BIN/'ncd_loop_graph'
    for name,streams in groups.items():
        folder=dest/('input-'+name);folder.mkdir()
        (folder/'marginals.txt').symlink_to(dest/'marginals.txt')
        sources=[]
        with (folder/'proposals.txt').open('w') as f:
            print('ranked-v2',p['/laserMapping/evaluation/loop_weight'],p[prefix+'consistency_distance'],
                  p[prefix+'consistency_angle_deg'],p[prefix+'exclusion_seconds'],p[prefix+'voxel'],file=f)
            for stream in streams:
                rows,information=inputs[stream]
                for row in rows:
                    i,j=int(row['id']),int(row['target'])
                    rank=int(row['rank'])
                    if not rank: continue  # coarse gate failures are preserved in ranked.csv
                    good=int(row['geometry'])
                    sources.append(dict(query=i,target=j,sources=[stream],rank=rank,geometry=good))
                    print(j,i,row['source'],rank,good,row['reason'],*(row[k] for k in POSE),
                          *(information[i,j] if good else [0.]*36),file=f)
        c.write_json(folder/'sources.json',sources)
        out=dest/name
        run([graph_worker,source,folder,out],dest/(name+'-solve.log'))
        (out/'optimized_map.pcd.yaml').write_text(yaml.safe_dump(
            dict(metadata,version='ncd_stage2_'+name+'_'+c.sha(out/'optimized_map.pcd')[:16])))
        (out/'raw_trajectory.tum').symlink_to(source/'raw_trajectory.tum')
        (out/'submaps').symlink_to(source/'submaps',target_is_directory=True)
        write_anchor_table(out,source,old)
    files={str(f.relative_to(dest)):c.sha(f) for f in dest.rglob('*') if f.is_file() and not f.name.endswith('.log')}
    software=[btc.BINARY,graph_worker,a.ROOT/'devel/lib/libloop_geometry.so',a.ROOT/'devel/lib/libbtc_core.so',Path(__file__).resolve()]
    c.write_json(dest/'capture.json',dict(source=str(source),source_hash=c.sha(source/'replay.json'),
                 repeat_hash=c.sha(repeat/'stage2_capture.json'),files=files,
                 software={str(f):c.sha(f) for f in software},groups=groups))


def score(root,dest,out,labels=None):
    protocol,source,old=btc.frozen_capture(root)
    sealed=c.read_json(dest/'capture.json')
    if sealed['source_hash']!=c.sha(source/'replay.json'):raise ValueError('wrong graph replay')
    groups=sealed['groups']
    if groups not in [{k:list(v) for k,v in g.items()} for g in (GROUPS,FACTORIAL)]:
        raise ValueError('unknown experiment groups')
    for name in groups:
        for f in ('graph_edges.csv','backend_summary.json','optimized_trajectory.tum','map_anchors.txt','graph_snapshot.txt',
                  'optimized_map.pcd','optimized_map.pcd.yaml','confirmation.csv','submaps.csv'):
            if c.sha(dest/name/f)!=sealed['files'][name+'/'+f]:raise ValueError('changed '+name+'/'+f)
    manifest_path=Path(protocol['run'])/'manifest.json'
    if c.sha(manifest_path)!=protocol['dependencies'][str(manifest_path)]:raise ValueError('changed original manifest')
    for f in ('submaps.csv','backend_summary.json','raw_trajectory.tum','graph_snapshot.txt'):
        scorer.checked(source,old,f)
    for i in range(len(snapshot_nodes(source/'graph_snapshot.txt'))):
        scorer.checked(source,old,'submaps/%d.pcd'%i)
    manifest=c.read_json(manifest_path)
    truth=scorer.truth_for(manifest,'easy'); split=manifest['split_ns']
    if labels is None:labels=easy.freeze_labels(source,truth,split)
    base,_=scorer.sensor_capture(root,'base');grid=c.read_tum(base/'raw_trajectory.tum').times
    c.new_dir(out)
    results={}
    for name in groups:
        folder=dest/name
        track=c.read_tum(folder/'optimized_trajectory.tum')
        paired=scorer.paired_report({name:track},truth,grid,split)
        labels_for_map=dict(labels,backend=c.read_json(folder/'backend_summary.json'))
        loops=easy.score_graph(folder,labels_for_map,easy.coverage(track,truth,split)['ok'])
        map_stats=paired['variants'][name]
        identity=c.map_identity(folder/'optimized_map.pcd',old['identity']['calibration'])
        alignment=c.align_easy(track,truth,split)
        alignment['usable']=bool(alignment['usable'] and easy.coverage(track,truth,split)['ok'])
        c.write_json(out/(name+'-alignment.json'),alignment)
        refs=out/(name+'-empty-reference.txt');refs.touch()
        ablation=out/(name+'-ablation')
        run([a.BIN/'ncd_graph_study',folder,refs,ablation],out/(name+'-ablation.log'))
        tracks={f.stem:c.read_tum(f) for f in ablation.glob('*.tum')
                if f.stem=='none' or f.stem.endswith('_original')}
        axes=a.compare_tracks(tracks,truth,grid,split)
        results[name]=dict(loops=loops,map=map_stats,identity=identity,
            official_p95=alignment['holdout_p95'],map_pass=alignment['usable'],
            ablation={k:v['holdout'] for k,v in axes['variants'].items()})
    c.write_json(out/'loop_maps.json',results)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage',choices=('capture','score'));p.add_argument('--study',type=Path,required=True)
    p.add_argument('--capture',type=Path,required=True);p.add_argument('--output',type=Path);p.add_argument('--repeat',type=Path)
    p.add_argument('--factorial',action='store_true')
    args=p.parse_args()
    if args.stage=='capture':
        if not args.repeat:p.error('capture requires --repeat')
        graph_capture(args.study.resolve(),args.repeat.resolve(),args.capture.resolve(),args.factorial)
    else:
        if not args.output:p.error('score requires --output')
        score(args.study.resolve(),args.capture.resolve(),args.output.resolve())
