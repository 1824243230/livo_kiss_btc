"""Seal and independently rescore the second-stage NCD envelope and its search decisions."""
import argparse
from collections import Counter
from pathlib import Path
import shutil
import tempfile

import numpy as np
import yaml

import accuracy_ncd as a
import ncd_btc_study as btc
import ncd_common as c
import ncd_easy as easy
import ncd_height_study as height
import ncd_loop_study as loops
import ncd_motion_stage2 as motion
import motion_ncd_study as historic
import research_ncd as research
import score_accuracy_ncd as original

ALL_OFFSETS=(*motion.OFFSETS,40,motion.CONTROL)
TIMED={'timed-weighted-off':('motion-weighted','off',ALL_OFFSETS),
       'timed-weighted-cold':('motion-weighted','cold',motion.OFFSETS),
       'timed-weighted-warm':('motion-weighted','warm',motion.OFFSETS),
       'timed-combined-warm':('motion-combined','warm',ALL_OFFSETS)}
CACHES=('off','cold','warm')
FULL={f'full-weighted-{cache}':('motion-weighted',cache,motion.OFFSETS) for cache in CACHES}


def paths_for(root):
    names=set(TIMED)|set(FULL)|{'btc-sealed','graph-repeat','height-repeat','loops','controls','challenge',
                                'motion-weighted','motion-combined','height-verified','loop-final','live-combined'}
    override=c.read_json(root/'layout.json') if (root/'layout.json').is_file() else {}
    if set(override)-names or any(not v or Path(v).name!=v or v in ('.','..') for v in override.values()):
        raise ValueError('invalid experiment attempt selector')
    paths={name:root/override.get(name,name) for name in names}
    if len(set(paths.values()))!=len(paths):raise ValueError('duplicate experiment attempt')
    return paths


def verified_run(folder):
    receipt=c.read_json(folder/'receipt.json')
    if not receipt.get('complete'):raise ValueError('unsealed run '+str(folder))
    plan=c.read_json(research.verified_file(folder,{'plan.json':receipt['plan']},'plan.json'))
    results=research.verified_file(folder,{'results.yaml':receipt['results']},'results.yaml')
    with results.open() as stream:
        data=yaml.load(stream,Loader=getattr(yaml,'CSafeLoader',yaml.SafeLoader))
    if len(data)!=len(plan['queries']) or [q['offset_s'] for q in plan['queries']]!=[q['offset_s'] for q in data]:
        raise ValueError('incomplete or changed query roster')
    return plan,data,receipt


def timed_out_rows(rows):
    return [r['offset_s'] for r in rows if not r.get('complete') and
            r.get('search_seconds',0.)>=r.get('budget_seconds',float('inf'))]


def extension_dir(root,mode,offset):
    return root/('extended-%s-%d'%(mode,offset))


def verify_competition(row,request,parameters):
    decision=row['decision']
    if (decision=='unique')!=('selected_pose' in row):
        raise ValueError('decision/pose mismatch')
    observations=request.get('verification',[])
    ids=[v['id'] for v in observations]
    if len(set(ids))!=len(ids): raise ValueError('reused observation')
    if request.get('reason'):
        if decision!='insufficient' or row.get('hypotheses'): raise ValueError('missing observation produced a decision')
        return
    survivors=[]
    for hypothesis in row.get('hypotheses',[]):
        checks=hypothesis.get('verification',[])
        if [v['id'] for v in checks]!=ids: raise ValueError('unverified competing candidate')
        passed=len(ids)==4
        for check,observation in zip(checks,observations):
            consistent=False
            if check['success']:
                prediction=np.asarray(hypothesis['pose'])@observation['relative']
                dx,deg=c.errors(prediction,np.asarray(check['pose']))
                if not np.allclose([dx,deg],[check['translation_m'],check['rotation_deg']],rtol=0.,atol=1e-6):
                    raise ValueError('reported correction differs from check pose')
                consistent=dx<=parameters['verify_translation'] and deg<=parameters['verify_rotation_deg']
            if consistent!=check['consistent']: raise ValueError('incorrect verification gate')
            passed=passed and consistent
        if passed!=hypothesis['survives']: raise ValueError('incorrect candidate survival')
        if passed: survivors.append(hypothesis['pose'])
    if decision.startswith('old_candidate_'):
        expected='old_candidate_survives' if survivors else 'old_candidate_rejected'
    elif not row.get('complete'): expected='incomplete'
    elif row.get('capacity_truncated') or len(ids)!=4: expected='insufficient'
    else:
        if not finished(row): raise ValueError('decision without completed in-budget coverage')
        expected=historic.decision(True,[True]*len(survivors))
    if decision!=expected: raise ValueError('decision disagrees with candidate competition')
    if decision=='unique' and not np.allclose(survivors[0],row['selected_pose'],rtol=0.,atol=1e-8):
        raise ValueError('reported pose differs from the verified winner')


def certified_row(row,plan_row,fit,truth,parameters=None):
    if parameters is None: parameters=dict(verify_translation=.20,verify_rotation_deg=3.)
    verify_competition(row,plan_row,parameters)
    t=(plan_row.get('stamps_ns') or [None])[0]
    ref=truth.at(t) if t is not None else None
    supported=(ref is not None and fit.get('usable') and len(fit.get('support',[]))>0 and
               np.min(np.linalg.norm(np.asarray(fit['support'])-ref[:3,3],axis=1))<=8.)
    if not supported:return 'UNSCORABLE'
    if row['decision']!='unique':return 'NO_FIX'
    dx,deg=c.errors(ref,np.asarray(fit['transform'])@row['selected_pose'])
    return 'CORRECT' if dx<=.5 and deg<=5. else 'WRONG'


def search_report(data,plan,folder,easy_truth,medium_truth,split,challenge=False):
    track=c.read_tum(folder/'optimized_trajectory.tum')
    fit=c.align_easy(track,easy_truth,split)
    if not easy.coverage(track,easy_truth,split)['ok']:fit['usable']=False
    transform=np.asarray(fit['transform']) if 'transform' in fit else None
    queries=[]
    for row,request in zip(data,plan['queries']):
        t=(request.get('stamps_ns') or [None])[0]
        ref=medium_truth.at(t) if t is not None else None
        def diagnostic(p):
            return list(c.errors(ref,transform@np.asarray(p))) if ref is not None and p is not None and transform is not None else None
        hypotheses=[]
        for h in row.get('hypotheses',[]):
            checks=h.get('verification',[])
            hypotheses.append(dict(error=diagnostic(h.get('pose')),pose=h.get('pose'),survives=h.get('survives'),
                checks=[{k:x.get(k) for k in ('id','consistent','translation_m','rotation_deg','overlap','rmse_m')}
                        for x in checks]))
        ranking=[]
        for r in row.get('ranking',[]):
            fit_result=r.get('fit',{})
            ranking.append(dict(id=r['id'],descriptor_score=r['score'],anchor_error=diagnostic(r['seed']),
                                fit_reason=fit_result.get('reason'),fit_error=diagnostic(fit_result.get('pose'))))
        stages=row.get('stages',[])
        stage_time=Counter()
        for current,next_stage in zip(stages,stages[1:]):
            if current['stage'] in ('correspondences','gicp','source_features','target_features','prepare_refinement'):
                stage_time[current['stage']]+=next_stage['seconds']-current['seconds']
        kiss_ids={(s['job'],s['level']) for s in stages if s['stage']=='gicp'}
        kiss_reasons=Counter(s['stage'][7:] for s in stages if s['stage'].startswith('result:') and
                             (s['job'],s['level']) in kiss_ids)
        polar_reasons=Counter(r['fit']['reason'] for r in row.get('ranking',[]) if 'fit' in r)
        verifiers=Counter(v['reason'] for h in row.get('hypotheses',[]) for v in h.get('verification',[]))
        out=dict(offset=row['offset_s'],decision=row['decision'],complete=row.get('complete',False),
                 certification=certified_row(row,request,fit,medium_truth,plan['parameters']),
                 ranking=ranking,hypotheses=hypotheses,levels=dict(Counter(level for w in row.get('work',[]) for level in w['levels'])),
                 reason=row.get('reason',row.get('search_reason')),gicp_calls=len(kiss_ids)+sum(polar_reasons.values()),
                 kiss_stage_seconds=dict(stage_time),
                 kiss_gicp_results=dict(kiss_reasons),polar_gicp_results=dict(polar_reasons),
                 verification_gicp_results=dict(verifiers),kiss_duplicates=sum(s['stage'].startswith('duplicate:') for s in stages),
                 retrieved_duplicates=row.get('retrieved_duplicates'))
        out.update({k:row.get(k) for k in ('budget_seconds','search_seconds','retrieval_seconds','overrun_seconds',
             'map_preparation_seconds','observation_available_seconds','verification_seconds','end_to_end_seconds','capacity_truncated')})
        if row['offset_s']==155 and ref is not None and hypotheses:
            anchors=original.local_anchor_pair(folder,easy_truth,medium_truth,t,np.eye(4),split)
            for h in hypotheses:
                h['nearby_lap_errors']={lap:list(c.errors(np.asarray(value['predicted']),np.asarray(h['pose'])))
                                          if 'predicted' in value else None for lap,value in anchors.items()}
        queries.append(out)
    official=[r for r in queries if not challenge and r['offset'] in motion.OFFSETS]
    rate=None
    if len(official)==4 and all(r['certification']!='UNSCORABLE' for r in official):
        rate=sum(r['certification']=='CORRECT' for r in official)/4.
    return dict(official=official,controls=[r for r in queries if r not in official],map_holdout_p95=fit.get('holdout_p95'),
                map_usable=fit['usable'],planned=len(official),certified_rate=rate)


def finished(row):
    return (row.get('complete',False) and not row.get('capacity_truncated',False) and
            row['search_seconds']<=row['budget_seconds'] and
            bool(row.get('work')) and all(w.get('levels') and w['residual'] not in ('depth limit','pending','footprint not established') and
                all(v=='completed' for v in w['levels']) for w in row.get('work',[])))


def semantic_differences(reference,fresh):
    def stable(row):
        return dict(decision=row['decision'],correspondences=row.get('correspondences',[]),
                    ordering=[(w['tile'],w['depth'],w['levels'],w['residual']) for w in row.get('work',[])],
                    stages=[(s['job'],s['level'],s['stage']) for s in row.get('stages',[])],
                    ranking=row.get('ranking',[]),candidates=row.get('hypotheses',[]),
                    selected=row.get('selected_pose'),reason=row.get('search_reason'))
    def difference(x,y,path):
        if isinstance(x,dict) and isinstance(y,dict):
            if x.keys()!=y.keys():return dict(path=path,only_off=sorted(x.keys()-y.keys()),only_variant=sorted(y.keys()-x.keys()))
            for key in sorted(x):
                found=difference(x[key],y[key],path+'/'+str(key))
                if found:return found
            return None
        if isinstance(x,list) and isinstance(y,list):
            for i,(left,right) in enumerate(zip(x,y)):
                found=difference(left,right,path+'/'+str(i))
                if found:return found
            if len(x)!=len(y):return dict(path=path,off_length=len(x),variant_length=len(y))
            return None
        if isinstance(x,float) and isinstance(y,(int,float)) and abs(x-y)<=1e-6:return None
        return None if x==y else dict(path=path,off=x,variant=y)
    base,variant=stable(reference),stable(fresh)
    findings=[difference(base[k],variant[k],k) for k in base]
    return [f for f in findings if f]


def compare_full(reference,fresh):
    return bool(finished(reference) and finished(fresh) and not semantic_differences(reference,fresh))


def synthetic(folder,software):
    ref=np.array(c.read_json(folder/'reference.json')['reference'])
    out={}
    for name in ('unique','repeated'):
        base_plan,base,_=verified_run(folder/name/'off')
        out[name]={}
        for cache in ('off','cold','warm'):
            plan,rows,receipt=verified_run(folder/name/cache)
            if plan!=dict(base_plan,cache=cache) or receipt['software']!=software:
                raise ValueError('mixed synthetic control')
            for q in plan['queries']:motion.assert_blind_row(q)
            if any(c.sha(p)!=v for p,v in receipt['bindings'].items()):raise ValueError('changed synthetic input')
            row=rows[0]
            verify_competition(row,plan['queries'][0],plan['parameters'])
            dx=c.errors(ref,row['selected_pose']) if 'selected_pose' in row else None
            out[name][cache]=dict(decision=row['decision'],error=dx,complete=row['complete'],
                corresponds_to_uncapped_control=compare_full(base[0],row),
                search_seconds=row['search_seconds'],map_preparation_seconds=row['map_preparation_seconds'],
                case_pass=finished(row) and ((dx is not None and dx[0]<=.5 and dx[1]<=5.) if name=='unique'
                                             else row['decision']=='ambiguous'))
    return out


def required_paths(root,study):
    folders=paths_for(root)
    paths=[study/'protocol.json',study/'scored/evidence.json',study/'scored/report.json',
           folders['btc-sealed']/'capture.json',folders['loops']/'capture.json',folders['controls']/'reference.json',
           folders['height-verified']/'height.json',folders['loop-final']/'loop_maps.json']
    if (root/'layout.json').exists():paths.append(root/'layout.json')
    paths.extend(folders[key]/'stage2_capture.json' for key in ('height-repeat','graph-repeat','live-combined'))
    batches=[folders[key] for key in (*TIMED,*FULL,'challenge')]
    batches.extend(folders['controls']/name/cache for name in ('unique','repeated') for cache in CACHES)
    for name,(_,mode,_) in FULL.items():
        batches.extend(extension_dir(root,mode,i) for i in timed_out_rows(verified_run(folders[name])[1]))
    for batch in batches:paths.extend(batch/f for f in ('receipt.json','plan.json','results.yaml'))
    for name in ('motion-weighted','motion-combined'):
        paths.extend(folders[name]/f for f in ('blind.json','protocol.json','map/bundle.json','map/index-input.json','map/descriptors.bin'))
    return paths


def software_files():
    scripts=('accuracy_ncd','evaluate_ncd','motion_ncd_study','ncd_btc_study','ncd_common','ncd_easy',
             'ncd_height_study','ncd_loop_study','ncd_motion_controls','ncd_motion_stage2','ncd_stage2_capture',
             'research_ncd','run_ncd_motion_matrix','score_accuracy_ncd','score_ncd_stage2')
    entries=[a.ROOT/'scripts'/(name+'.py') for name in scripts]
    entries.extend(a.BIN/name for name in ('ncd_graph_study','ncd_motion_match','ncd_loop_graph','ncd_btc_replay','fastlivo_mapping'))
    entries.extend(a.ROOT/'devel/lib'/('lib'+name+'.so') for name in ('lio','laser_mapping','loop_closure','loop_geometry','localization','btc_core'))
    entries.extend(a.PACKAGE/path for path in ('tools/ncd/ncd_motion_match.cpp','tools/ncd/ncd_polar.h','tools/ncd/ncd_loop_graph.cpp',
        'tools/ncd/ncd_graph_study.cpp','tools/ncd/ncd_btc_replay.cpp','src/localization/kiss_relocalizer.cpp','src/localization/localization_map.cpp',
        'src/loop/loop_closure.cpp','src/loop/loop_geometry.cpp','src/localization/registration_features.h','src/frontend/voxel_map.cpp','src/mapper/LIVMapper.cpp',
        'src/mapper/LIVMapperLoop.cpp','include/ncd_search_trace.h','include/localization.h','include/voxel_map.h','include/LIVMapper.h'))
    entries.extend(a.ROOT/path for path in ('src/btc_descriptor/src/btc.cpp','src/btc_descriptor/include/btc.h',
        'src/kiss_matcher/kiss_matcher/core/kiss_matcher/ROBINMatching.cpp',
        'src/kiss_matcher/kiss_matcher/core/kiss_matcher/ROBINMatching.hpp','.deps/install/lib/libkiss_matcher_core.a'))
    return entries


def seal_evidence(root,study,dest):
    if dest.exists():raise ValueError('evidence seal already exists')
    inputs=required_paths(root,study)
    for p in inputs:
        if p.name=='receipt.json':verified_run(p.parent)
        if p.name=='stage2_capture.json' and not c.read_json(p).get('complete'):raise ValueError('unfinished sensor capture')
    files={str(p):c.sha(p) for p in sorted(inputs)}
    archive=root/'software'
    if archive.exists():raise ValueError('software archive already exists')
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        snapshot=Path(tmp)/'software'
        entries={}
        for p in software_files():
            key=str(p.relative_to(a.ROOT))
            target=snapshot/key
            target.parent.mkdir(exist_ok=True,parents=True)
            shutil.copy2(p,target)
            entries[key]=c.sha(target)
        snapshot.rename(archive)
    c.write_json(dest,dict(version=2,files=files,software=entries))


def verify_plan(frozen,actual,cache,timeout,offsets,reuse_refinement=True):
    selected=[q for q in frozen['queries'] if q['offset_s'] in offsets]
    if [q['offset_s'] for q in selected]!=list(offsets):
        raise ValueError('unexpected frozen query roster')
    for q in selected:motion.assert_blind_row(q)
    expected=dict(frozen,cache=cache,parameters=dict(frozen['parameters'],match_timeout=timeout),queries=selected)
    if 'reuse_refinement' in actual or not reuse_refinement:
        expected['reuse_refinement']=reuse_refinement
    if actual!=expected:raise ValueError('worker plan differs from frozen sensor inputs or search policy')


def live_comparison(study,folder,offline,truth,split,labels=None):
    _,source,origin=btc.frozen_capture(study)
    receipt=c.read_json(folder/'stage2_capture.json')
    if (not receipt['complete'] or receipt['source']!=c.sha(source/'replay.json') or
        receipt['params'].get('/laserMapping/evaluation/loop_retrieval')!='combined'):
        raise ValueError('unbound live loop replay')
    for file in ('raw_trajectory.tum','optimized_trajectory.tum','graph_edges.csv','backend_summary.json',
                 'graph_snapshot.txt','optimized_map.pcd','optimized_map.pcd.yaml','submaps.csv'):
        original.checked(folder,receipt,file)
    raw_digest=receipt['files']['raw_trajectory.tum']
    nodes=loops.snapshot_nodes(source/'graph_snapshot.txt')
    identical=raw_digest==origin['files']['raw_trajectory.tum'] and all(
        c.sha(original.checked(folder,receipt,'submaps/%d.pcd'%i))==origin['files']['submaps/%d.pcd'%i] for i in range(len(nodes)))
    if not identical:raise ValueError('unexpected front-end difference in loop-only live replay')
    track=c.read_tum(folder/'optimized_trajectory.tum')
    if labels is None:labels=easy.freeze_labels(source,truth,split)
    labels=dict(labels,backend=c.read_json(folder/'backend_summary.json'))
    evaluated=easy.score_graph(folder,labels,easy.coverage(track,truth,split)['ok'])
    recorded={(e['a'],e['b']) for e in offline['loops']['edges']}
    live={(e['a'],e['b']) for e in evaluated['edges']}
    return dict(same_inputs=len(nodes),only_online=sorted(live-recorded),only_offline=sorted(recorded-live),
                correct_edges=evaluated['correct_edges'],wrong_edges=evaluated['wrong_edges'],hits=evaluated['H'],
                opportunities=evaluated['P'],holdout_p95=c.align_easy(track,truth,split).get('holdout_p95'))


def score(study,root,seal_path,out):
    seal=c.read_json(seal_path)
    expected={str(p) for p in required_paths(root,study)}
    if set(seal['files'])!=expected:raise ValueError('stage-two evidence roster differs')
    for p,digest in seal['files'].items():
        if c.sha(p)!=digest:raise ValueError('changed stage-two evidence: '+p)
    if set(seal['software'])!={str(p.relative_to(a.ROOT)) for p in software_files()}:
        raise ValueError('incomplete research software archive')
    for path,digest in seal['software'].items():
        if c.sha(root/'software'/path)!=digest:raise ValueError('changed frozen software '+path)
        if (path.startswith('scripts/') or path.endswith(('/ncd_graph_study','libloop_geometry.so'))) and c.sha(a.ROOT/path)!=digest:
            raise ValueError('use the sealed scoring software '+path)
    c.new_dir(out)
    folders=paths_for(root)
    protocol,source,_=btc.frozen_capture(study)
    manifest=c.read_json(Path(protocol['run'])/'manifest.json')
    easy_truth=original.truth_for(manifest,'easy');medium_truth=original.truth_for(manifest,'medium')
    labels=easy.freeze_labels(source,easy_truth,manifest['split_ns'])
    btc.score(study,folders['btc-sealed'],out/'btc',labels)
    if c.read_json(folders['loops']/'capture.json')['repeat_hash']!=c.sha(folders['graph-repeat']/'stage2_capture.json'):
        raise ValueError('mixed graph marginals')
    loops.score(study,folders['loops'],out/'loops',labels)
    height.score(study,out/'height',folders['height-repeat'])
    software=c.read_json(folders['timed-weighted-off']/'receipt.json')['software']
    report=dict(evidence_sha256=c.sha(seal_path),loops={},motion={},height=c.read_json(out/'height/height.json'),
                software=software,controls=synthetic(folders['controls'],software))
    report['capture_versions']={}
    for case in ('btc-sealed','loops','live-combined','graph-repeat','height-repeat'):
        filename='capture.json' if case in ('btc-sealed','loops') else 'stage2_capture.json'
        record=c.read_json(folders[case]/filename)
        observed=record.get('software',record.get('bindings',{}))
        changes={}
        for pathname,digest in observed.items():
            relative=str(Path(pathname).relative_to(a.ROOT))
            final=seal['software'].get(relative)
            if final is not None and final!=digest:
                changes[relative]=dict(captured=digest,archived_final=final)
        report['capture_versions'][case]=dict(receipt_sha256=c.sha(folders[case]/filename),differs_from_final=changes)
    graph_repeat=c.read_json(folders['graph-repeat']/'stage2_capture.json')
    live=c.read_json(folders['live-combined']/'stage2_capture.json')
    observations='constraint_observations.csv'
    if c.sha(original.checked(folders['graph-repeat'],graph_repeat,observations))!=c.sha(original.checked(folders['live-combined'],live,observations)):
        raise ValueError('live and frozen loop covariance observations differ')
    if c.sha(out/'loops/loop_maps.json')!=c.sha(folders['loop-final']/'loop_maps.json') or c.sha(out/'height/height.json')!=c.sha(folders['height-verified']/'height.json'):
        raise ValueError('independent score differs from frozen graph/height scores')
    loop_rows=c.read_json(out/'loops/loop_maps.json')
    for name,row in loop_rows.items():
        report['loops'][name]=dict(final_hits=row['loops']['H'],opportunities=row['loops']['P'],
            correct_edges=row['loops']['correct_edges'],wrong_edges=row['loops']['wrong_edges'],unknown_edges=row['loops']['unknown_edges'],
            loop_verdict=row['loops']['verdict'],official_p95=row['official_p95'],map_pass=row['map_pass'])
    report['live_combined']=live_comparison(study,folders['live-combined'],loop_rows['combined'],easy_truth,manifest['split_ns'],labels)
    full={}
    hardware=c.read_json(folders['timed-weighted-off']/'receipt.json')['hardware']
    medium,medium_receipt=original.sensor_capture(study,'medium')
    for name,(prep,cache,offsets) in {**TIMED,**FULL}.items():
        folder=folders[prep];receipt=c.read_json(folder/'map/bundle.json')
        prior=historic.require_sensor_map(folder/'map',receipt)
        plan,rows,run=verified_run(folders[name])
        protocol2=c.read_json(folder/'protocol.json')
        frozen=c.read_json(research.verified_file(folder,{'blind.json':protocol2['blind']},'blind.json'))
        verify_plan(frozen,plan,cache,30. if name in TIMED else 240.,offsets)
        if (run['bindings']['protocol']!=c.sha(folder/'protocol.json') or run['bindings']['bundle']!=c.sha(folder/'map/bundle.json')
            or run['software']!=software or str(prior)!=plan['map'] or plan['bank']!=str(folder/'map/descriptors.bin')
            or protocol2['source']!=c.sha(medium/'replay.json') or protocol2['bundle']!=run['bindings']['bundle']):
            raise ValueError('mixed map, software or sensor capture')
        if receipt['group']!=prep[len('motion-'):]:raise ValueError('unexpected source map')
        if any(run['hardware'][k]!=v for k,v in hardware.items() if k!='cpus' or name in TIMED):
            raise ValueError('incompatible hardware, threads or timed affinity')
        for q in plan['queries']:
            if q.get('reason'):continue
            for p in [q['cloud']]+[v['cloud'] for v in q['verification']]:
                key=str(Path(p).relative_to(medium))
                if c.sha(p)!=protocol2['query_files'][p] or protocol2['query_files'][p]!=medium_receipt['files'][key]:
                    raise ValueError('changed Medium scan')
        batch=search_report(rows,plan,prior.parent,easy_truth,medium_truth,manifest['split_ns'])
        batch.update(hardware=run['hardware'],polar_index_preparation_seconds=receipt['index_prepare_seconds'])
        report['motion'][name]=batch
        if name in FULL:full[cache]=rows
    report['extensions']=[]
    for mode,group in full.items():
        retries=timed_out_rows(group)
        _,_,parent=verified_run(folders['full-weighted-'+mode])
        blind=c.read_json(folders['motion-weighted']/'blind.json')
        for index,old_row in enumerate(group):
            offset=old_row['offset_s']
            if offset not in retries:continue
            plan,extended,receipt=verified_run(extension_dir(root,mode,offset))
            verify_plan(blind,plan,mode,600.,[offset])
            if receipt['software']!=software or receipt['bindings']!=parent['bindings'] or receipt['hardware']!=parent['hardware']:
                raise ValueError('extended diagnostic differs from original sensor or hardware identity')
            group[index]=extended[0]
            report['extensions'].append(dict(cache=mode,offset=offset,old_seconds=old_row['search_seconds'],
                budget_seconds=600.,search_seconds=extended[0]['search_seconds'],complete=finished(extended[0]),
                decision=extended[0]['decision'],receipt_sha256=c.sha(extension_dir(root,mode,offset)/'receipt.json')))
    report['cache_equivalence']={}
    for cache in ('cold','warm'):
        report['cache_equivalence'][cache]=[dict(offset=x['offset_s'],both_complete=finished(x) and finished(y),
            equivalent=compare_full(x,y) if finished(x) and finished(y) else None,
            differences=semantic_differences(x,y) if finished(x) and finished(y) else None,
            correspondence_prefix_equal=all(i==j for i,j in zip(x.get('correspondences',[]),y.get('correspondences',[]))),
            compared_correspondence_jobs=min(len(x.get('correspondences',[])),len(y.get('correspondences',[]))))
            for x,y in zip(full['off'],full[cache])]
    plan,rows,archived=verified_run(folders['challenge'])
    old=original.batch_folder(study,'original-recheck','receipt.json')
    _,old_plan,_=original.verified_batch(study,'original-recheck',protocol,False,old/'receipt.json')
    med=Path(protocol['study'])/'medium'
    motion.add_checks(old_plan,med,research.checked_capture(med)['files'])
    if (plan!=dict(old_plan,strategy='recheck_long',cache='off') or archived['software']!=software or
            archived['bindings']!={'original':c.sha(old/'receipt.json'),'medium':c.sha(med/'replay.json'),'map':c.sha(plan['map'])}):
        raise ValueError('unbound archived challenge')
    report['archived_155']=search_report(rows,plan,Path(plan['map']).parent,easy_truth,medium_truth,manifest['split_ns'],challenge=True)
    prior_receipt=original.batch_folder(study,'candidate-round_robin','receipt.json')/'receipt.json'
    _,baseline_plan,baseline_rows=original.verified_batch(study,'candidate-round_robin',protocol,True,prior_receipt)
    polar=c.read_json(folders['motion-weighted']/'blind.json')
    if (baseline_plan['map']!=polar['map'] or baseline_plan['parameters']!=polar['parameters'] or
            any(q.get('cloud')!=r.get('cloud') for q,r in zip(baseline_plan['queries'][:4],polar['queries'][:4]))):
        raise ValueError('unpaired round-robin baseline')
    report['round_robin_baseline']=dict(receipt=c.sha(prior_receipt),observations=3,
        official=[dict(offset=r['offset_s'],decision=r['decision'],complete=r['complete'],
                       search_seconds=r['search_seconds']) for r in baseline_rows if r['offset_s'] in motion.OFFSETS])
    previous=c.read_json(study/'scored/report.json')
    historical={p:h for p,h in protocol['dependencies'].items() if p.endswith('summary.json')}
    if any(c.sha(p)!=h for p,h in historical.items()):raise ValueError('changed historical summary')
    report['historical_sha256']=historical
    report['static']=previous['static']
    if original.read_static(protocol,None,out)!=report['static']:
        raise ValueError('static roster differs from original acceptance')
    report['timed_summary']={}
    for name in TIMED:
        rows=report['motion'][name]['official']
        report['timed_summary'][name]=dict(
            complete=sum(r['complete'] for r in rows),unique=sum(r['decision']=='unique' for r in rows),
            within_budget=sum(r['search_seconds'] is not None and r['search_seconds']<=30. for r in rows),
            finished_levels=sum(r['levels'].get('completed',0) for r in rows),
            initial_gicp=sum(r['gicp_calls'] for r in rows),over_budget_seconds=[r['overrun_seconds'] for r in rows],
            search_seconds=[r['search_seconds'] for r in rows],certified_rate=report['motion'][name]['certified_rate'])
    control_rows=report['motion']['timed-combined-warm']['controls']
    real=next(q for q in control_rows if q['offset']==motion.CONTROL)
    if real['certification']=='UNSCORABLE':real_verdict='INSUFFICIENT'
    else:real_verdict='PASS' if real['certification']=='CORRECT' else 'FAIL'
    eq=[v['equivalent'] for rows in report['cache_equivalence'].values() for v in rows]
    cache_grade='FAIL' if False in eq else ('INSUFFICIENT' if None in eq else 'PASS')
    report['verdicts']=dict(loop_acceptance={k:v['loop_verdict'] for k,v in report['loops'].items()},
        map_accuracy={k:'PASS' if v['map_pass'] else 'FAIL' for k,v in report['loops'].items()},
        static=report['static']['original']['verdict'],real_positive=real_verdict,
        archived_alias='PASS' if report['archived_155']['controls'][0]['decision']=='old_candidate_rejected' else 'FAIL',
        synthetic='PASS' if all(row['case_pass'] for case in report['controls'].values() for row in case.values()) else 'FAIL',
        real_cache_equivalence=cache_grade)
    c.write_json(out/'report.json',report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=('seal','score'));p.add_argument('--study',required=True,type=Path)
    p.add_argument('--run',required=True,type=Path);p.add_argument('--seal',required=True,type=Path)
    p.add_argument('--output',type=Path)
    args=p.parse_args();root=args.run.resolve();study=args.study.resolve()
    if args.mode=='seal':
        seal_evidence(root,study,args.seal)
    else:score(study,root,args.seal.resolve(),args.output.resolve())
