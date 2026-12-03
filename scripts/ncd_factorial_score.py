"""Evaluate the preregistered loop retrieval factors separately from edge reweighting."""
import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

import accuracy_ncd as a
import ncd_btc_study as btc
import ncd_common as c
import ncd_easy as easy
import ncd_loop_study as loops
import ncd_loop_repair as repair
import score_accuracy_ncd as scoring


def weights(study,capture,dest):
    source,receipt,_=repair.truths(study)
    seal=c.read_json(capture/'capture.json')
    if seal['source_hash']!=c.sha(source/'replay.json'):raise ValueError('different raw graph')
    c.new_dir(dest)
    inputs=dest/'input';inputs.mkdir()
    for name,record in [('proposals.txt','input-D/proposals.txt'),('marginals.txt','marginals.txt')]:
        (inputs/name).symlink_to(scoring.checked(capture,seal,record).resolve())
    plan=c.read_json(scoring.checked(capture,seal,'cloud_nearest.json'))
    (inputs/'cloud_integrity.txt').write_text(''.join('%d %d\n'%(n['id'],n.get('cloud_complete') is True) for n in plan['nodes']))
    (inputs/'weight_gates.txt').write_text(' '.join(str(plan[k]) for k in ('radius','min_overlap','max_rmse','min_eigen_ratio'))+'\n')
    for mode in ('mask','directional','limited'):
        out=dest/mode
        loops.run([a.BIN/'ncd_loop_graph',source,inputs,out,mode],dest/(mode+'.log'))
        meta=yaml.safe_load((capture/'D/optimized_map.pcd.yaml').read_text())
        meta['version']='round2_'+mode+'_'+c.sha(out/'optimized_map.pcd')[:16]
        (out/'optimized_map.pcd.yaml').write_text(yaml.safe_dump(meta))
    sums={str(f.relative_to(dest)):c.sha(f) for f in dest.rglob('*') if f.is_file() and f.suffix!='.log'}
    c.write_json(dest/'capture.json',dict(source=c.sha(capture/'capture.json'),files=sums))


def paired_seed_trials(rows,reference,budget):
    def scheduled(data):
        selected=[(int(r['source']),int(r['rank']),int(r['target']),int(r['weak'])) for r in data if int(r['rank'])]
        weak=Counter(source for source,_,_,is_weak in selected if is_weak)
        if any(n>budget for n in weak.values()):raise ValueError('weak candidate budget exceeded')
        return selected
    current,baseline=scheduled(rows),scheduled(reference)
    if current!=baseline:raise ValueError('seed comparison changed target identities or order')
    return dict(identical_order=True,targets=len(current),weak=sum(row[-1] for row in current))


def online(capture,live,out):
    if set(live)!=set('ABCD'):raise ValueError('all four live factorial groups are required')
    seal=c.read_json(capture/'capture.json');report={};proposals={}
    for case,path in live.items():
        r=c.read_json(path/'stage2_capture.json')
        if (not r['complete'] or r['source']!=seal['source_hash']
                or r['params'].get('/laserMapping/evaluation/loop_retrieval')!='combined'
                or r['params'].get('/laserMapping/evaluation/btc_consensus')!=(case in ('B','D'))
                or r['params'].get('/laserMapping/evaluation/independent_nearest')!=(case in ('C','D'))):
            raise ValueError('unbound live factorial')
        selected=btc.csv_rows(scoring.checked(path,r,'selections.csv'))
        replay=btc.csv_rows(scoring.checked(capture,seal,case+'/selections.csv'))
        def endpoints(rows):return {(row['a'],row['b']) for row in rows if row['loop']=='1'}
        actual=endpoints(btc.csv_rows(scoring.checked(path,r,'graph_edges.csv')))
        expected=endpoints(btc.csv_rows(scoring.checked(capture,seal,case+'/graph_edges.csv')))
        if selected!=replay or actual!=expected:raise ValueError('online graph selections differ in '+case)
        folder=Path(seal['source']);origin=c.read_json(folder/'replay.json')
        if any(r['files'].get('submaps/%d.pcd'%i)!=origin['files']['submaps/%d.pcd'%i] for i in range(181)):
            raise ValueError('live and frozen point identities differ')
        if case in 'ABC':proposals[case]=btc.csv_rows(scoring.checked(path,r,'source_proposals.csv'))
        work={}
        for stream in loops.FACTORIAL[case]:
            filename='measured-'+stream+'/registration_work.csv'
            for row in btc.csv_rows(scoring.checked(capture,seal,filename)):
                key=(row['query'],row['source'],row['rank'],row['target'])
                if key in work:raise ValueError('duplicate registration work identity')
                work[key]=int(row['icp_calls'])
        executed={}
        for row in selected:
            key=(row['source'],row['proposal'],row['rank'],row['target'])
            executed[key]=0 if row['decision']=='after_selection' else work[key]
        if set(executed)!=set(work) or len(selected)!=len(executed):
            raise ValueError('incomplete online registration roster')
        if case in ('B','D'):
            observed=btc.csv_rows(scoring.checked(path,r,'candidate_trials.csv'))
            measured={(row['source'],'btc',row['rank'],row['target']):int(row['icp_passes'])
                      for row in observed if int(row['rank'])}
            if measured!={k:v for k,v in executed.items() if k[1]=='btc'}:
                raise ValueError('live BTC call counts differ from the paired measurements')
        report[case]=dict(selection_rows=len(selected),loop_edges=len(actual),seal=c.sha(path/'stage2_capture.json'),
            icp_calls_by_query=[dict(query=int(q),source=source,rank=int(rank),target=int(target),calls=n)
                                for (q,source,rank,target),n in executed.items()],
            actual_icp_calls={source:sum(v for k,v in executed.items() if k[1]==source) for source in ('btc','nearest')},
            precomputed_icp_calls={source:sum(v for k,v in work.items() if k[1]==source) for source in ('btc','nearest')})
        trajectory='optimized_trajectory.tum';cloud='optimized_map.pcd'
        live_track=c.read_tum(scoring.checked(path,r,trajectory))
        frozen_track=c.read_tum(scoring.checked(capture,seal,case+'/'+trajectory))
        if not np.array_equal(live_track.times,frozen_track.times):raise ValueError('different trajectory times')
        a,b=live_track.poses,frozen_track.poses
        angles=Rotation.from_matrix(a[:,:3,:3].transpose(0,2,1)@b[:,:3,:3]).magnitude()
        files=[scoring.checked(path,r,cloud),scoring.checked(capture,seal,case+'/'+cloud)]
        xyz=[c.read_cloud(file) for file in files]
        errors=[cKDTree(xyz[1-i]).query(points,k=1)[0] for i,points in enumerate(xyz)]
        report[case]['trajectory']=dict(common=len(a),max_translation_m=float(np.max(np.linalg.norm(a[:,:3,3]-b[:,:3,3],axis=1))),
                                       max_angle_deg=float(np.degrees(angles.max())))
        report[case]['exported_clouds']=dict(order=['live','frozen'],sha256=[c.sha(file) for file in files],
                points=[len(points) for points in xyz],nearest_p95_m=[float(np.percentile(e,95)) for e in errors],
                nearest_max_m=[float(e.max()) for e in errors])
    for case,source in [('B','nearest'),('C','btc')]:
        original=[r for r in proposals['A'] if r['source']==source]
        fresh=[r for r in proposals[case] if r['source']==source]
        if not original or original!=fresh:raise ValueError('unchanged live source differs in '+case)
        report[case]['unchanged_source_rows']=len(original)
    c.new_dir(out);c.write_json(out/'online.json',dict(capture=c.sha(capture/'capture.json'),groups=report))


def measure_work(capture,out):
    seal=c.read_json(capture/'capture.json')
    source=Path(seal['source'])
    if c.sha(source/'replay.json')!=seal['source_hash']:raise ValueError('changed source for replay integrity')
    receipt=c.read_json(source/'replay.json')
    c.new_dir(out);files={}
    software={str(path):c.sha(path) for path in (btc.BINARY,a.ROOT/'devel/lib/libbtc_core.so',a.ROOT/'devel/lib/libloop_geometry.so')}
    for stream in dict.fromkeys(s for group in loops.FACTORIAL.values() for s in group):
        prior=c.read_json(scoring.checked(capture,seal,stream+'.json'))
        plan=out/(stream+'.json')
        c.write_json(plan,dict(prior,nodes=btc.bound_nodes(source,receipt,prior['nodes'])))
        files[plan.name]=c.sha(plan)
        replay=out/stream
        loops.run([btc.BINARY,plan,replay]+(['nearest'] if stream in ('nearest','cloud_nearest') else []),out/(stream+'.log'))
        for product in ('queries.csv','ranked.csv','candidates.csv','measurements.txt','candidate_trials.csv','registration_work.csv'):
            key='measured-'+stream+'/'+product
            if product in ('candidate_trials.csv','registration_work.csv') and key not in seal['files']:continue
            if c.sha(replay/product)!=c.sha(scoring.checked(capture,seal,key)):
                raise ValueError('counter-instrumented worker changed '+stream+'/'+product)
        key=stream+'/registration_work.csv'
        files[key]=c.sha(out/key)
    if any(c.sha(path)!=digest for path,digest in software.items()):
        raise ValueError('worker changed during measurement')
    c.write_json(out/'work.json',dict(files=files,software=software,capture=c.sha(capture/'capture.json')))


def historical_controls(old_score,anchor_score):
    root=old_score.parent.parent
    report=root/'final-score/report.json'
    report_hash=c.sha(report)
    if report_hash!=c.sha(root/'independent-score/report.json'):
        raise ValueError('historical scoring reports differ')
    evidence=c.read_json(report)['evidence']
    single=root/'single-edges/scores.json'
    for file in (old_score,single):
        if c.sha(file)!=evidence.get(str(file.resolve())):
            raise ValueError('historical score identity mismatch: '+str(file))
    if c.sha(old_score)!=anchor_score['input_hashes']['legacy_scores']:
        raise ValueError('anchor and factorial historical score differ')
    return c.read_json(old_score)['combined'],c.read_json(single),report_hash


def score(study,capture,weighted,anchor,old_score,out,work=None):
    source,receipt,manifest=repair.truths(study)
    truth=scoring.truth_for(manifest,'easy');split=manifest['split_ns']
    seal=c.read_json(capture/'capture.json');other=c.read_json(weighted/'capture.json')
    if other['source']!=c.sha(capture/'capture.json') or seal['source_hash']!=c.sha(source/'replay.json'):
        raise ValueError('mixed factorial or weight captures')
    roster=c.read_json(anchor/'score.json')
    old,historical,old_report=historical_controls(old_score,roster)
    if c.sha(anchor/'submaps.csv')!=roster['input_hashes']['anchor_table']:raise ValueError('changed time protocol')
    labels=easy.freeze_labels(anchor,truth,split,'precise')
    laps=roster['frozen_laps']
    base,_=scoring.sensor_capture(study,'base');grid=c.read_tum(base/'raw_trajectory.tum').times
    c.new_dir(out)
    work_seal=c.read_json(work/'work.json') if work else None
    if work_seal and work_seal['capture']!=c.sha(capture/'capture.json'):
        raise ValueError('work counter and graph receipts differ')
    result={};masked=None;mask_inputs=None
    for group in [*loops.FACTORIAL,'mask','directional','limited']:
        area,record=(capture,seal) if group in loops.FACTORIAL else (weighted,other)
        folder=area/group
        for name in ('graph_edges.csv','graph_snapshot.txt','backend_summary.json','optimized_map.pcd','optimized_trajectory.tum'):
            scoring.checked(area,record,group+'/'+name)
        track=c.read_tum(folder/'optimized_trajectory.tum')
        summary=c.read_json(folder/'backend_summary.json')
        scored=easy.score_graph(folder,dict(labels,backend=summary),easy.coverage(track,truth,split)['ok'],
                                (laps['first'],laps['second']))
        paired=scoring.paired_report({'trial':track},truth,grid,split)['variants']['trial']['holdout']
        official=c.align_easy(track,truth,split)
        entry=dict(loops=scored,holdout=paired,official_p95=official['holdout_p95'],map_pass=official['usable'],
                   map_sha256=c.sha(folder/'optimized_map.pcd'))
        if group in loops.FACTORIAL:
            streams=loops.FACTORIAL[group]
            candidates={}
            for s in streams:
                p='measured-'+s+'/'
                rows=btc.csv_rows(scoring.checked(capture,seal,p+'ranked.csv'))
                coarse=btc.csv_rows(scoring.checked(capture,seal,p+'candidates.csv'))
                timing=btc.csv_rows(scoring.checked(capture,seal,p+'timing.csv'))
                candidates[s]=dict(ranked_sha256=c.sha(capture/(p+'ranked.csv')),
                    queries={q:[r for r in rows if int(r['id'])==q] for q in laps['second']},
                    coarse={q:[r for r in coarse if int(r['id'])==q] for q in laps['second']},
                    timings=timing,precomputed_targets=sum(int(r['rank'])>0 for r in rows))
                work_file=p+'registration_work.csv'
                if work_seal or work_file in seal['files']:
                    counter=scoring.checked(work,work_seal,s+'/registration_work.csv') if work_seal else scoring.checked(capture,seal,work_file)
                    work_rows=btc.csv_rows(counter)
                    candidates[s]['work_by_query']={q:[r for r in work_rows if int(r['query'])==q] for q in laps['second']}
                    candidates[s]['frozen_worker_icp_calls']=sum(int(r['icp_calls']) for r in work_rows)
                if s in ('refit1','refit2','seed2'):
                    trials=btc.csv_rows(scoring.checked(capture,seal,p+'candidate_trials.csv'))
                    candidates[s]['trials_by_query']={q:[r for r in trials if int(r['source'])==q] for q in laps['second']}
                    candidates[s]['precomputed_icp_passes']=sum(int(r['icp_passes']) for r in trials)
                    candidates[s]['extra_target_budget']=1 if s=='refit1' else 2
            selection=btc.csv_rows(scoring.checked(capture,seal,group+'/selections.csv'))
            entry.update(sources=list(streams),candidates=candidates,selections=selection)
        else:
            rows=btc.csv_rows(scoring.checked(weighted,other,group+'/edge_support.csv'))
            accepted=[(int(r['target']),int(r['source'])) for r in rows if r['decision']=='verified']
            measured=(folder/'graph_edges.csv').read_bytes()
            if masked is None:masked,mask_inputs=measured,rows
            elif measured!=masked or rows!=mask_inputs:raise ValueError('weight ablation changed endpoints or measurements')
            entry.update(support=rows,verified_endpoints=accepted)
        entry['recall_gate_pass']=(scored['Q']==90 and scored['H']>=45 and scored['wrong_edges']==0
             and scored['unknown_edges']==0 and scored['graph_complete'] and scored['roster_complete'] and scored['trajectory_coverage_ok'])
        entry['false_edge_reasons']=dict(Counter('place_label' if e['place'] is False else 'relative_pose_tolerance'
                        for e in scored['edges'] if e['correct'] is False))
        result[group]=entry
    if result['A']['loops']['H']!=old['loops']['H'] or result['A']['map_sha256']!=c.sha(anchor/'optimized_map.pcd'):
        raise ValueError('frozen A graph did not reproduce')
    for left,right,source_name in [('A','B','nearest'),('A','C','similarity_060')]:
        if result[left]['candidates'][source_name]!=result[right]['candidates'][source_name]:
            raise ValueError('untreated source changed')
    def trials(stream):return btc.csv_rows(scoring.checked(capture,seal,'measured-'+stream+'/candidate_trials.csv'))
    seed_control=paired_seed_trials(trials('refit2'),trials('seed2'),2)
    paired_seed_trials(trials('refit1'),trials('refit1'),1)
    c.write_json(out/'result.json',dict(groups=result,seed_control=seed_control,source_sha256=c.sha(capture/'capture.json'),
                 weight_sha256=c.sha(weighted/'capture.json'),fixed_laps=laps,
                 no_loop=scoring.paired_report({'off':c.read_tum(source/'raw_trajectory.tum')},truth,grid,split)['variants']['off']['holdout'],
                 historical_single_edges=historical,historical_report_sha256=old_report))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage',choices=('weights','work','score','online'))
    for key in ('study','capture','weight','anchor','old-score','work','out'):
        p.add_argument('--'+key,type=Path,required=key in ('study','capture','out'))
    p.add_argument('--live',action='append',default=[])
    args=p.parse_args()
    if args.stage=='weights':weights(args.study.resolve(),args.capture.resolve(),args.out.resolve())
    elif args.stage=='work':measure_work(args.capture.resolve(),args.out.resolve())
    elif args.stage=='online':online(args.capture.resolve(),{k:Path(v).resolve() for k,v in (s.split('=',1) for s in args.live)},args.out.resolve())
    else:score(args.study.resolve(),args.capture.resolve(),args.weight.resolve(),args.anchor.resolve(),args.old_score.resolve(),args.out.resolve(),args.work)
