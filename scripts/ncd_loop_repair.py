"""Paired regression evidence for the NCD retrieval and relocalization repair."""
import argparse
from collections import Counter
import os
from pathlib import Path
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation


import accuracy_ncd as a
import ncd_btc_study as btc
import ncd_common as c
import ncd_easy as easy
import ncd_loop_study as loops
import ncd_motion_stage2 as motion
import motion_ncd_study as historic_motion
import score_accuracy_ncd as scoring
import score_ncd_stage2 as stage


def truths(study):
    protocol, source, origin = btc.frozen_capture(study)
    path = Path(protocol['run']) / 'manifest.json'
    if protocol['dependencies'][str(path)] != c.sha(path):
        raise ValueError('changed manifest')
    manifest = c.read_json(path)
    return source, origin, manifest


def solve(worker, source, inputs, out, libraries=None):
    env = os.environ.copy()
    if libraries:
        env['LD_LIBRARY_PATH'] = str(libraries) + ':' + env.get('LD_LIBRARY_PATH', '')
    start = time.monotonic()
    with out.with_suffix('.log').open('w') as log:
        subprocess.run([worker, source, inputs, out], env=env, check=True, stdout=log, stderr=log)
    return time.monotonic() - start


def paired_rows(before, after):
    def table(result):
        rows = {r['query']: r for r in result['queries']}
        if len(rows) != len(result['queries']) or len(rows) != result['Q']:
            raise ValueError('missing or duplicate second-lap query')
        return rows
    a_rows, b_rows = table(before), table(after)
    if a_rows.keys() != b_rows.keys():
        raise ValueError('changed second-lap roster')
    paired = []
    for i in sorted(a_rows):
        a_row, b_row = a_rows[i], b_rows[i]
        if any(a_row[key] != b_row[key] for key in ('opportunity','eligible_targets','unknown_targets')):
            raise ValueError('changed opportunities')
        paired.append(dict(query=i, opportunity=a_row['opportunity'], before=a_row['outcome'], after=b_row['outcome']))
    return paired


def ablate(study, prior, root, out):
    source, origin, manifest = truths(study)
    truth = scoring.truth_for(manifest,'easy')
    split = manifest['split_ns']
    labels = easy.freeze_labels(source,truth,split)
    base,_ = scoring.sensor_capture(study,'base')
    grid = c.read_tum(base/'raw_trajectory.tum').times
    capture = c.read_json(root/'loops/capture.json')
    history = c.read_json(prior/'loops/capture.json')
    if history['source_hash'] != capture['source_hash'] or capture['source_hash'] != c.sha(source/'replay.json'):
        raise ValueError('mixed frontend captures')
    builds = root/'hash-build'
    for file,digest in c.read_json(builds/'identity.json').items():
        if c.sha(builds/file) != digest: raise ValueError('changed ablation binary '+file)
    c.new_dir(out)
    digest = {}
    results = {}
    for name in ('original','combined'):
        current = root/'loops'/('input-'+name)
        proposal = scoring.checked(root/'loops',capture,str(current.relative_to(root/'loops')/'proposals.txt'))
        lines = proposal.read_text().splitlines()
        header = ' '.join(lines[0].split()[1:])
        streams = {}
        for stream in loops.GROUPS[name]:
            folder = root/('hash-'+stream)
            info = {}
            for line in (folder/'measurements.txt').read_text().splitlines():
                i,j,*values = line.split()
                info[int(i),int(j)] = list(map(float,values))
            streams[stream] = btc.csv_rows(folder/'queries.csv'),info
            for file in ('queries.csv','measurements.txt'): digest[str(folder/file)] = c.sha(folder/file)
        hash_rows = [' '.join(map(str,[j,i,*edge['pose'],*edge['information']]))
                     for (i,j),edge in sorted(loops.merge_measurements(streams).items())]
        chosen = {(row['source'],row['target'],row['proposal'],row['rank'])
                  for row in btc.csv_rows(root/'loops'/name/'selections.csv') if row['decision']=='selected'}
        ranked = []
        for line in lines[1:]:
            j,i,stream,rank,good,reason,*values = line.split()
            if (i,j,stream,rank) in chosen:
                ranked.append(' '.join([j,i,*values]))
        if len(ranked) != len(chosen): raise ValueError('lost selected measurement')
        original = scoring.checked(prior/'loops',history,'input-'+name+'/proposals.txt').read_text().splitlines()
        results[name] = {}
        for label,data in [('original',original),('hash',[header,*hash_rows]),('rank',[header,*ranked])]:
            inp = out/(name+'-'+label+'-input')
            inp.mkdir()
            (inp/'proposals.txt').write_text('\n'.join(data)+'\n')
            (inp/'marginals.txt').symlink_to(scoring.checked(root/'loops',capture,'marginals.txt'))
            folder = out/(name+'-'+label)
            elapsed = solve(builds/'ncd_loop_graph',source,inp,folder,builds)
            track = c.read_tum(folder/'optimized_trajectory.tum')
            graph = easy.score_graph(folder,dict(labels,backend=c.read_json(folder/'backend_summary.json')),easy.coverage(track,truth,split)['ok'])
            alignment = c.align_easy(track,truth,split)
            results[name][label] = dict(loops=graph,holdout=scoring.paired_report({label:track},truth,grid,split)['variants'][label]['holdout'],
                official_p95=alignment['holdout_p95'],map_pass=alignment['usable'],map_sha=c.sha(folder/'optimized_map.pcd'),
                confirmation=dict(Counter((row['innovation'],row['adjacent'],row['optimized']).__repr__() for row in btc.csv_rows(folder/'confirmation.csv'))),
                solve_seconds=elapsed,measurements=len(data)-1)
            for f in (inp/'proposals.txt',inp/'marginals.txt',folder/'graph_edges.csv',folder/'map_anchors.txt'):
                digest[str(f)] = c.sha(f)
        current_result = c.read_json(root/'score-first/loop_maps.json')[name]
        results[name]['paired_queries'] = paired_rows(results[name]['original']['loops'],current_result['loops'])
    c.write_json(out/'results.json',dict(groups=results,inputs=digest,source=capture['source_hash'],historic_binary=c.read_json(builds/'identity.json')))


def reframe(study, root, out):
    source,_,_ = truths(study)
    c.new_dir(out)
    folder = root/'loops/input-combined'
    baseline = root/'loops/combined'
    def decisions(path):
        return {name:btc.csv_rows(path/name) for name in ('confirmation.csv','selections.csv')}
    # Both CSV decisions and committed graph endpoints are independently checked.
    def endpoints(path):
        return sorted((int(r['a']),int(r['b'])) for r in btc.csv_rows(path/'graph_edges.csv') if r['loop']=='1')
    rows = (source/'graph_snapshot.txt').read_text().splitlines()
    count = int(rows[0].split()[0])
    results = {}
    for label,angle in [('translate',0.),('rotate_translate',.73)]:
        rot = Rotation.from_euler('z',angle)
        shift = np.array([100.,0.,0.]) if angle==0 else np.array([100.,-32.,8.])
        path = out/label
        path.mkdir()
        (path/'submaps').symlink_to(source/'submaps',target_is_directory=True)
        def change(row):
            fields=row.split()
            xyz=rot.apply(np.array(fields[1:4],float))+shift
            quat=(rot*Rotation.from_quat(np.array(fields[4:8],float))).as_quat()
            return ' '.join([fields[0],*(format(v,'.17g') for v in [*xyz,*quat])])
        (path/'graph_snapshot.txt').write_text('\n'.join([rows[0],*(change(v) for v in rows[1:count+1]),*rows[count+1:]])+'\n')
        (path/'raw_trajectory.tum').write_text('\n'.join(change(v) for v in (source/'raw_trajectory.tum').read_text().splitlines())+'\n')
        (path/'proposals.txt').symlink_to(folder/'proposals.txt')
        B = np.kron(np.eye(2),rot.as_matrix())
        with (path/'marginals.txt').open('w') as f:
            for row in (folder/'marginals.txt').read_text().splitlines():
                i,t,*values=row.split()
                cov=B@np.asarray(values,float).reshape(6,6)@B.T
                print(i,t,*(format(v,'.17g') for v in cov.ravel()),file=f)
        dest=path/'graph'
        solve(a.BIN/'ncd_loop_graph',path,path,dest)
        same=all(btc.csv_rows(dest/file)==expected for file,expected in decisions(baseline).items())
        results[label]=dict(same_decisions=same,same_edges=endpoints(dest)==endpoints(baseline),edges=endpoints(dest))
        if not same or not results[label]['same_edges']: raise ValueError('graph decisions changed after '+label)
    c.write_json(out/'results.json',results)


def frozen_pair(prior):
    plan,rows,receipt=stage.verified_run(prior/'full-weighted-off')
    ix=next(i for i,q in enumerate(plan['queries']) if q['offset_s']==65)
    query=plan['queries'][ix]
    winners=[h['pose'] for h in rows[ix]['hypotheses'] if h['survives']]
    if len(winners)!=2: raise ValueError('expected the frozen two-place competition')
    return (dict(plan,strategy='recheck_long',queries=[dict(query,archived_pose=p) for p in winners]),
            {'original_results':receipt['results'],'original_plan':receipt['plan'],'map':c.sha(plan['map'])})


def frozen65(prior,out):
    plan,bindings=frozen_pair(prior)
    motion.execute(out,plan,bindings)


def check_control_plan(plan,rows,expected):
    if plan!=expected or len(plan['queries'])!=len(rows):
        raise ValueError('changed archived pose, map or verification roster')
    for q,r in zip(plan['queries'],rows):
        h=r['hypotheses'][0]
        if not np.allclose(q['archived_pose'],h['pose'],rtol=0.,atol=1e-10):
            raise ValueError('reported a different archived candidate')
        if [v['id'] for v in q['verification']] != [v['id'] for v in h['verification']]:
            raise ValueError('different verification observation')
        for v in h['verification']:
            if not v.get('success'): continue
            if v.get('consistent') != (v['translation_m']<=plan['parameters']['verify_translation'] and
                                        v['rotation_deg']<=plan['parameters']['verify_rotation_deg']):
                raise ValueError('inconsistent archived correction threshold')


def challenge_results(single, pair):
    def verified(row):
        if len(row.get('hypotheses',[])) != 1 or 'selected_pose' in row:
            raise ValueError('expected one diagnostic frozen pose')
        hypothesis = row['hypotheses'][0]
        checks = hypothesis.get('verification',[])
        if len(checks) != 4 or len({v['id'] for v in checks}) != 4:
            raise ValueError('incomplete long-baseline control')
        survives = all(v['success'] and v['consistent'] for v in checks)
        if survives != hypothesis['survives'] or row['decision'] != ('old_candidate_survives' if survives else 'old_candidate_rejected'):
            raise ValueError('control decision is inconsistent with its observations')
        return hypothesis
    old = verified(single)
    if single['offset_s']!=155 or len(pair)!=2 or any(row['offset_s']!=65 for row in pair):
        raise ValueError('changed frozen test roster')
    hypotheses = [verified(row) for row in pair]
    separation = c.errors(np.array(hypotheses[0]['pose']), np.array(hypotheses[1]['pose']))
    if separation[0]<=.20 and separation[1]<=3.: raise ValueError('duplicate control pose')
    return dict(old155=old, old155_decision=single['decision'], places65=hypotheses, separation65=separation,
                competition65=historic_motion.decision(True,[h['survives'] for h in hypotheses]),
                old155_long_baseline_pass=all(v['success'] and v['consistent'] for v in old['verification'][:3]) and
                    old['verification'][3]['success'] and not old['verification'][3]['consistent'],
                two_place_control_pass=all(h['survives'] for h in hypotheses))


def budget_results(search):
    rows=search['official']
    if [r['offset'] for r in rows]!=list(motion.OFFSETS): raise ValueError('incomplete budget roster')
    if any(r['decision']=='unique' and (not r['complete'] or r['search_seconds']>r['budget_seconds']) for r in rows):
        raise ValueError('unique decision without completed in-budget search')
    return dict(planned=len(rows), complete=sum(r['complete'] for r in rows),
                within_budget=sum(r['complete'] and r['search_seconds']<=r['budget_seconds'] for r in rows),
                classifications=dict(Counter(r['decision'] for r in rows)), certification=search['certified_rate'])


def single_edges(study,root,out):
    source,_,manifest=truths(study)
    c.new_dir(out)
    sensor=out/'sensor'
    sensor.mkdir()
    graph=root/'ablation/combined-original/graph_snapshot.txt'
    for path in (graph,source/'raw_trajectory.tum'):
        (sensor/path.name).symlink_to(path)
    refs=out/'empty-reference.txt';refs.touch()
    loops.run([a.BIN/'ncd_graph_study',sensor,refs,out/'tracks'],out/'solve.log')
    names=('none','edge_73_156_original','edge_75_163_original')
    tracks={name:c.read_tum(out/'tracks'/(name+'.tum')) for name in names}
    base,_=scoring.sensor_capture(study,'base')
    result=a.compare_tracks(tracks,scoring.truth_for(manifest,'easy'),c.read_tum(base/'raw_trajectory.tum').times,manifest['split_ns'])
    c.write_json(out/'scores.json',dict(inputs={str(p):c.sha(p) for p in (graph,source/'raw_trajectory.tum',a.BIN/'ncd_graph_study')},
                 holdout={k:v['holdout'] for k,v in result['variants'].items()}))


def easy_evidence(study,prior,root):
    source,origin,manifest=truths(study)
    split=manifest['split_ns']
    truth=scoring.truth_for(manifest,'easy')
    capture=c.read_json(root/'loops/capture.json')
    final=c.read_json(root/'score-first/loop_maps.json')
    if final != c.read_json(root/'score-second/loop_maps.json'): raise ValueError('independent Easy scores disagree')
    ablation=c.read_json(root/'ablation/results.json')['groups']
    historic=c.read_json(prior/'independent/loops/loop_maps.json')
    historical_score=prior/'loop-final/loop_maps.json'
    if c.read_json(prior/'evidence.json')['files'][str(historical_score)]!=c.sha(historical_score) or historic!=c.read_json(historical_score):
        raise ValueError('historical independently scored graph results differ from the sealed reference')
    hist_seal=c.read_json(prior/'evidence.json')
    prior_graph=c.read_json(prior/'loops/capture.json')
    if hist_seal['files'][str(prior/'loops/capture.json')]!=c.sha(prior/'loops/capture.json'): raise ValueError('unsealed historical graph')
    easy_report={}
    for name,group in loops.GROUPS.items():
        case=final[name]
        selected=btc.csv_rows(scoring.checked(root/'loops',capture,name+'/selections.csv'))
        confirmed=btc.csv_rows(scoring.checked(root/'loops',capture,name+'/confirmation.csv'))
        row_stages={}
        for stream in group:
            ranked=btc.csv_rows(scoring.checked(root/'loops',capture,'measured-'+stream+'/ranked.csv'))
            coarse=btc.csv_rows(scoring.checked(root/'loops',capture,'measured-'+stream+'/candidates.csv'))
            row_stages[stream]=dict(coarse=len(coarse),votes=sum(int(r['votes']) for r in coarse),
                eligible=sum(int(r['rank'])>0 for r in ranked),geometry=sum(int(r['geometry']) for r in ranked),
                query156=[r for r in ranked if r['id']=='156' and r['target'] in ('70','71')])
        if c.sha(prior/'loops'/name/'graph_edges.csv')!=prior_graph['files'][name+'/graph_edges.csv']:
            raise ValueError('changed historical graph')
        easy_report[name]=dict(before={k:historic[name]['loops'][k] for k in ('H','P','Q','wrong_edges','unknown_edges','precision','recall')},
            after={k:case['loops'][k] for k in ('H','P','Q','correct_edges','wrong_edges','unknown_edges','precision','recall','verdict')},
            paired=paired_rows(historic[name]['loops'],case['loops']), stages=row_stages,
            selected=dict(Counter(r['decision'] for r in selected)),adjacent=sum(r['adjacent']=='1' for r in confirmed),
            official_p95=case['official_p95'],map_pass=case['map_pass'],holdout=case['map']['holdout'],identity=case['identity'],
            single_edge={k:v for k,v in case['ablation'].items() if k in ('none','edge_73_156_original','edge_75_163_original')},
            ablations={k:dict(hits=v['loops']['H'],map_p95=v['official_p95'],edges=v['loops']['edges']) for k,v in ablation.get(name,{}).items() if k!='paired_queries'})
    live=root/'live-final'
    online=stage.live_comparison(study,live,final['combined'],truth,split)
    live_receipt=c.read_json(live/'stage2_capture.json')
    repeat=c.read_json(root/'loops-final/capture.json')
    btc_lib=str(a.ROOT/'devel/lib/libbtc_core.so')
    if repeat['software'][btc_lib]!=live_receipt['software'][btc_lib] or repeat['source_hash']!=capture['source_hash']:
        raise ValueError('final graph repeat used different production BTC build or frontend')
    if repeat['repeat_hash']!=capture['repeat_hash']: raise ValueError('different anchor marginals')
    for name,value in capture['files'].items():
        if repeat['files'].get(name)!=value or c.sha(root/'loops-final'/name)!=value:
            raise ValueError('final-build frozen outputs differ: '+name)
    for name,group in loops.GROUPS.items():
        for stream in group:
            timings=btc.csv_rows(scoring.checked(root/'loops-final',repeat,'measured-'+stream+'/timing.csv'))
            easy_report[name]['stages'][stream]['precomputation_ms_p95']={
                k:float(np.percentile([float(r[k]) for r in timings],95))
                for k in ('rank_ms','extraction_ms','precomputed_geometry_ms')}
        choices=btc.csv_rows(scoring.checked(root/'loops-final',repeat,name+'/selections.csv'))
        gates=btc.csv_rows(scoring.checked(root/'loops-final',repeat,name+'/confirmation.csv'))
        easy_report[name]['innovation_pass']=sum(r['innovation']=='1' for r in gates)
        easy_report[name]['query156_selections']=[r for r in choices if r['source']=='156']
        easy_report[name]['query156_confirmation']=[r for r in gates if r['source']=='156']
    online['final_graph_receipt']=c.sha(root/'loops-final/capture.json')
    online['btc_binary']=repeat['software'][btc_lib]
    def ordered_selection(path):
        return sorted(tuple(row[k] for k in ('source','target','proposal','rank','decision')) for row in btc.csv_rows(path))
    online['same_selection']=ordered_selection(scoring.checked(live,live_receipt,'selections.csv'))==ordered_selection(scoring.checked(root/'loops',capture,'combined/selections.csv'))
    if not online['same_selection'] or online['only_online'] or online['only_offline']:
        raise ValueError('production and frozen graph disagree on the same sensor roster')
    times=btc.csv_rows(scoring.checked(live,live_receipt,'backend_timing.csv'))
    online['timing_ms']={k:{'median':float(np.median([float(r[k]) for r in times])),
                           'p95':float(np.percentile([float(r[k]) for r in times],95))} for k in ('query_ms','verification_ms','optimization_ms')}
    previous_timing=btc.csv_rows(prior/'live-combined/backend_timing.csv')
    online['historic_timing_ms']={k:{'median':float(np.median([float(r[k]) for r in previous_timing])),
                    'p95':float(np.percentile([float(r[k]) for r in previous_timing],95))} for k in online['timing_ms']}
    example=c.read_json(root/'query156-plan.json')
    real_ids=[int(Path(q['cloud']).stem) for q in example['nodes']]
    if real_ids!=[70,71,156]: raise ValueError('unexpected descriptor reproduction roster')
    votes={}
    for name in ('baseline-query156','hash-query156'):
        votes[name]={real_ids[int(r['target'])]:int(r['votes']) for r in btc.csv_rows(root/name/'candidates.csv') if r['id']=='2'}
    oracle=btc.csv_rows(root/'oracle156/oracle.csv')
    if {(int(r['query']),int(r['target'])) for r in oracle}!={(2,0),(2,1)} or len(oracle)!=2:
        raise ValueError('incomplete real descriptor oracle')
    for row in oracle:
        if int(row['indexed']) != int(row['exhaustive']) or votes['hash-query156'][real_ids[int(row['target'])]]!=int(row['exhaustive']):
            raise ValueError('frozen descriptor oracle mismatch')
    return dict(easy=easy_report,online=online,query156_votes=votes,oracle156=oracle,historic_single_edge=c.read_json(root/'single-edges/scores.json'),
                reframe=c.read_json(root/'reframe/results.json'))


def paired_control(root,out):
    # Repeated known places exercise several global seeds and every later scan.
    # Repeating a query in one process exposes cold and warm GICP target construction.
    control=root/'final-controls/repeated/off'
    plan,_,receipt=stage.verified_run(control)
    c.new_dir(out)
    rows=[]
    for name,reuse in [('independent',False),('reuse',True)]:
        folder=out/name
        motion.execute(folder,dict(plan,reuse_refinement=reuse,queries=plan['queries']*2),receipt['bindings'])
        _,cases,evidence=stage.verified_run(folder)
        for row in cases:
            stage.verify_competition(row,plan['queries'][0],plan['parameters'])
        rows.append((cases,evidence))
    (reference,left),(cached,right)=rows
    if left['hardware']!=right['hardware'] or left['software']!=right['software']:
        raise ValueError('different hardware or build for paired control')
    result=[]
    for a_row,b_row in zip(reference,cached):
        def logical(row):
            return dict(row,stages=[s for s in row.get('stages',[]) if s['stage']!='prepare_refinement'])
        delta=stage.semantic_differences(logical(a_row),logical(b_row))
        def timing(row):
            return {key:row[key] for key in ('target_builds','source_builds','target_prepare_seconds','source_prepare_seconds','gicp_seconds','search_seconds','end_to_end_seconds')}
        result.append(dict(complete=stage.finished(a_row) and stage.finished(b_row),differences=delta,
                           independent=timing(a_row),reuse=timing(b_row)))
    c.write_json(out/'scores.json',dict(hardware=left['hardware'],cases=result,receipts={name:c.sha(out/name/'receipt.json') for name in ('independent','reuse')}))


def report(study,prior,root,out):
    source,origin,manifest=truths(study)
    split=manifest['split_ns']
    truth=scoring.truth_for(manifest,'easy')
    medium=scoring.truth_for(manifest,'medium')
    easy_output=easy_evidence(study,prior,root)
    sections={}
    raw={}
    software=None
    bindings={}
    for group,prepared,reuse in [('weighted',prior/'motion-weighted',True),('combined',root/'motion-combined',True),('independent',prior/'motion-weighted',False)]:
        protocol=c.read_json(prepared/'protocol.json')
        frozen=c.read_json(scoring.checked(prepared,{'files':{'blind.json':protocol['blind']}},'blind.json'))
        bundle=c.read_json(scoring.checked(prepared,{'files':{'map/bundle.json':protocol['bundle']}},'map/bundle.json'))
        map_folder=Path(frozen['map']).parent
        if map_folder==source:
            scoring.checked(source,origin,'optimized_trajectory.tum')
            scoring.checked(source,origin,'optimized_map.pcd')
        else:
            if map_folder!=root/'loops/combined': raise ValueError('unexpected map for certification')
            graph_seal=c.read_json(root/'loops/capture.json')
            for key in ('optimized_trajectory.tum','optimized_map.pcd','submaps.csv'):
                scoring.checked(root/'loops',graph_seal,'combined/'+key)
        for path,digest in bundle['bindings'].items():
            if c.sha(path)!=digest: raise ValueError('changed map binding '+path)
        for seconds in ([30,240] if reuse else [240]):
            name='final-%s-%d'%(group,seconds)
            plan,rows,receipt=stage.verified_run(root/name)
            if receipt['bindings']!=dict(protocol=c.sha(prepared/'protocol.json'),bundle=protocol['bundle']):
                raise ValueError('unbound motion input')
            stage.verify_plan(frozen,plan,'off',seconds,motion.OFFSETS,reuse)
            for q in plan['queries']:
                if q.get('reason'): continue
                for path in [q['cloud']]+[v['cloud'] for v in q['verification']]:
                    if c.sha(path)!=protocol['query_files'][path]: raise ValueError('changed motion observation')
            if software is None: software=receipt['software']
            if receipt['software']!=software: raise ValueError('mixed search binaries')
            bindings[name]=c.sha(root/name/'receipt.json')
            search=stage.search_report(rows,plan,Path(plan['map']).parent,truth,medium,split)
            for item,row in zip(search['official'],rows):
                item['refinement']={k:row.get(k) for k in ('target_builds','source_builds','target_prepare_seconds','source_prepare_seconds','gicp_seconds')}
            sections[name]=dict(summary=budget_results(search),details=search)
            raw[name]=rows
    equiv=[]
    def algorithm_stages(row):
        return dict(row,stages=[s for s in row.get('stages',[]) if s['stage']!='prepare_refinement'])
    for baseline,fresh in zip(raw['final-independent-240'],raw['final-weighted-240']):
        complete=stage.finished(baseline) and stage.finished(fresh)
        diff=stage.semantic_differences(algorithm_stages(baseline),algorithm_stages(fresh)) if complete else None
        equiv.append(dict(offset=fresh['offset_s'],both_complete=complete,semantic_differences=diff))
    challenge_plan,single,single_receipt=stage.verified_run(root/'final-challenge')
    pair_plan,pair,pair_receipt=stage.verified_run(root/'frozen65')
    real_plan,real,real_receipt=stage.verified_run(root/'real-positive')
    if any(x['software']!=software for x in (single_receipt,pair_receipt,real_receipt)):
        raise ValueError('mixed control software')
    positive_protocol=c.read_json(prior/'motion-weighted/protocol.json')
    positive_bindings=dict(protocol=c.sha(prior/'motion-weighted/protocol.json'),bundle=positive_protocol['bundle'])
    if real_receipt['bindings']!=positive_bindings: raise ValueError('unbound real holdout control')
    stage.verify_plan(c.read_json(prior/'motion-weighted/blind.json'),real_plan,'off',240,[motion.CONTROL])
    for q in real_plan['queries']:
        for path in [q['cloud']]+[v['cloud'] for v in q['verification']]:
            if c.sha(path)!=positive_protocol['query_files'][path]: raise ValueError('changed real holdout observation')
    for name in ('final-challenge','frozen65','real-positive'): bindings[name]=c.sha(root/name/'receipt.json')
    old=scoring.batch_folder(study,'original-recheck','receipt.json')
    protocol=a.read_protocol(study)
    _,expected,_=scoring.verified_batch(study,'original-recheck',protocol,False,old/'receipt.json')
    med=Path(protocol['study'])/'medium'
    motion.add_checks(expected,med,stage.research.checked_capture(med)['files'])
    check_control_plan(challenge_plan,single,dict(expected,strategy='recheck_long',cache='off'))
    if single_receipt['bindings']!=dict(original=c.sha(old/'receipt.json'),medium=c.sha(med/'replay.json'),map=c.sha(expected['map'])):
        raise ValueError('changed 155 challenge source')
    expected,expected_bindings=frozen_pair(prior)
    check_control_plan(pair_plan,pair,expected)
    if pair_receipt['bindings']!=expected_bindings: raise ValueError('changed 65 competition source')
    challenge=challenge_results(single[0],pair)
    challenge['155_source_map']=challenge_plan['map']
    challenge['65_source_map']=pair_plan['map']
    challenge['155_observations']=challenge_plan['queries'][0]['verification']
    challenge['155_diagnostics']=stage.search_report(single,challenge_plan,Path(challenge_plan['map']).parent,truth,medium,split,True)['controls']
    challenge['65_diagnostics']=stage.search_report(pair,pair_plan,Path(pair_plan['map']).parent,truth,medium,split,True)['controls']
    controls=stage.synthetic(root/'final-controls',software)
    real_search=stage.search_report(real,real_plan,Path(real_plan['map']).parent,truth,medium,split,True)
    historic={}
    hist_seal=c.read_json(prior/'evidence.json')
    frozen=c.read_json(prior/'motion-weighted/blind.json')
    for seconds,key in ((30,'timed-weighted-off'),(240,'full-weighted-off')):
        path=stage.paths_for(prior)[key]
        previous,old_rows,receipt=stage.verified_run(path)
        old_seal=hist_seal['files'][str(path/'receipt.json')]
        if old_seal!=c.sha(path/'receipt.json'): raise ValueError('historical search inputs changed')
        roster=stage.ALL_OFFSETS if seconds==30 else motion.OFFSETS
        stage.verify_plan(frozen,previous,'off',seconds,roster)
        fresh,_,new_receipt=stage.verified_run(root/('final-weighted-%d'%seconds))
        query_pairs=[(q,row) for q,row in zip(previous['queries'],old_rows) if q['offset_s'] in motion.OFFSETS]
        if [q for q,row in query_pairs]!=fresh['queries'] or receipt['bindings']!=new_receipt['bindings']:
            raise ValueError('before/after observations or map differ')
        old_search=stage.search_report([row for q,row in query_pairs],fresh,Path(previous['map']).parent,truth,medium,split)
        def outline(row):
            return {k:row[k] for k in ('decision','complete','levels','search_seconds','verification_seconds','end_to_end_seconds','certification')}
        new_search=sections['final-weighted-%d'%seconds]['details']
        historic[str(seconds)]=dict(receipt=old_seal,hardware=receipt['hardware'],current_hardware=new_receipt['hardware'],software=receipt['software'],
            summary=budget_results(old_search),pairs=[dict(offset=x['offset'],before=outline(x),after=outline(y))
                                                      for x,y in zip(old_search['official'], new_search['official'])])
    static=scoring.read_static(a.read_protocol(study),None,out)['original']
    if static!=c.read_json(prior/'independent/report.json')['static']['original']:
        raise ValueError('historical static evaluation differs from frozen roster')
    paired_control_scores=c.read_json(root/'same-core/scores.json')
    for mode,digest in paired_control_scores['receipts'].items():
        folder=root/'same-core'/mode
        if c.sha(folder/'receipt.json')!=digest: raise ValueError('changed paired control receipt')
        stage.verified_run(folder)
    hardware={name:c.read_json(root/name/'receipt.json')['hardware'] for name in ('final-independent-240','final-weighted-240')}
    if static['eligible']==0 and static['success_rate'] is not None: raise ValueError('undefined static rate')
    c.new_dir(out)
    evidence={str(p):c.sha(p) for p in [study/'protocol.json',source/'replay.json',root/'loops/capture.json',
        prior/'loops/capture.json',prior/'evidence.json',root/'same-core/scores.json',prior/'independent/report.json',prior/'independent/loops/loop_maps.json',
        root/'score-first/loop_maps.json',root/'score-second/loop_maps.json',root/'ablation/results.json',
        root/'reframe/results.json',root/'oracle156/oracle.csv',root/'loops-final/capture.json',root/'single-edges/scores.json',root/'live-final/stage2_capture.json',Path(__file__).resolve()]}
    c.write_json(out/'report.json',dict(**easy_output,static=static,motion=sections,historic_motion=historic,paired_refinement=equiv,paired_hardware=hardware,same_core_control=paired_control_scores,frozen_challenges=challenge,synthetic=controls,real_control=real_search,
        evidence=evidence,receipts=bindings,software=software))
    
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('ablate','reframe','frozen65','single-edges','paired-control','report'))
    for name in ('study','prior','root','output'):
        parser.add_argument('--'+name,type=lambda s:Path(s).resolve(),required=True)
    args=parser.parse_args()
    if args.stage=='ablate': ablate(args.study,args.prior,args.root,args.output)
    elif args.stage=='reframe': reframe(args.study,args.root,args.output)
    elif args.stage=='paired-control': paired_control(args.root,args.output)
    elif args.stage=='single-edges': single_edges(args.study,args.root,args.output)
    elif args.stage=='frozen65': frozen65(args.prior,args.output)
    else: report(args.study,args.prior,args.root,args.output)
