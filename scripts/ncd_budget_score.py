"""Run paired Medium budgets and score geometry independently of map certification."""
import argparse
import os
import platform
import subprocess
from itertools import combinations
from pathlib import Path

import motion_ncd_study as old_motion

import numpy as np
import yaml

import ncd_common as c
import ncd_loop_repair as repair
import ncd_motion_stage2 as motion
import ncd_visual_recheck as camera
import score_accuracy_ncd as scoring
import score_ncd_stage2 as stage

MODES={'base-cold':('cold',False,False),'reuse-cold':('cold',True,False),
       'base-warm':('warm',False,False),'reuse-warm':('warm',True,False),
       'prune-warm':('warm',True,True)}


def profile_preparation(name,prepared,root,out):
    """Repeat only map preparation on the same CPUs as the sealed search."""
    c.new_dir(out)
    worker=motion.a.BIN/'ncd_motion_match'
    sources=(worker,motion.a.ROOT/'devel/lib/liblocalization.so',motion.a.PACKAGE/'src/localization/localization_map.cpp',
             motion.a.PACKAGE/'tools/ncd/ncd_motion_match.cpp',motion.a.PACKAGE/'src/localization/registration_features.h')
    software={str(p):c.sha(p) for p in sources}
    pairs={}
    for cache in ('cold','warm'):
        batch=root/(name+'-base-'+cache+'-240')
        plan,_,receipt=stage.verified_run(batch)
        hw=receipt['hardware']
        if receipt['bindings']['protocol']!=c.sha(prepared/'protocol.json') or plan['cache']!=cache:
            raise ValueError('map profile differs from the registered map or cache mode')
        if hw['host']!=platform.node() or hw['machine']!=platform.machine() or hw['threads']!=plan['parameters']['threads']:
            raise ValueError('map profile hardware differs from search')
        result=out/(cache+'.yaml')
        subprocess.run(['taskset','-c',','.join(map(str,hw['cpus'])),str(worker),'--profile-map',
                        str(batch/'plan.json'),str(result)],check=True)
        pairs[cache]=dict(hardware=hw,plan=receipt['plan'],geometry_receipt=c.sha(batch/'receipt.json'),
                          result=c.sha(result))
    if any(c.sha(p)!=value for p,value in software.items()):raise ValueError('map profiler changed during run')
    c.write_json(out/'profiles.json',dict(map=name,software=software,measurements=pairs))


def preparation_profile(folder,cache,batch,receipt):
    profiles=c.read_json(folder/'profiles.json')
    entry=profiles['measurements'][cache]
    file=folder/(cache+'.yaml')
    if (profiles['map']!=folder.name or not profiles['software']
            or any(c.sha(path)!=digest for path,digest in profiles['software'].items())
            or entry['hardware']!=receipt['hardware'] or entry['plan']!=receipt['plan']
            or entry['geometry_receipt']!=c.sha(batch/'receipt.json') or entry['result']!=c.sha(file)):
        raise ValueError('map profile does not belong to the paired search')
    data=yaml.safe_load(file.read_text())
    timer_keys=('map_preparation_seconds','bank_load_seconds','root_extraction_seconds','root_prewarm_seconds')
    if (data['cache']!=cache or data['root_levels']<=0 or not 0<=data['root_indexes_built']<=data['root_levels']
            or (cache=='cold' and (data['root_indexes_built'] or data['root_prewarm_seconds']))
            or any(not np.isfinite(data[k]) or data[k]<0 for k in timer_keys)
            or sum(data[k] for k in timer_keys[1:])>data[timer_keys[0]]+1e-6):
        raise ValueError('invalid root index preparation profile')
    return dict(measurement='separate map-only run on search CPUs',receipt=c.sha(folder/'profiles.json'),**data)


def certify(map_p95,static_eligible,trial_outcomes,static_successes=None):
    if static_eligible<0 or (static_successes is not None and not 0<=static_successes<=static_eligible):
        raise ValueError('invalid static trial counts')
    static_rate=static_successes/static_eligible if static_eligible and static_successes is not None else None
    qualified=(map_p95 is not None and len(map_p95)==2 and
               np.isfinite(map_p95).all() and 0<=map_p95[0]<=.1 and 0<=map_p95[1]<=1.)
    rate=None
    if qualified and trial_outcomes and all(v is not None for v in trial_outcomes):
        rate=sum(trial_outcomes)/len(trial_outcomes)
    return dict(map_qualified=bool(qualified),original_static_rate=static_rate,motion_rate=rate)


def matrix(name,prepared,root):
    for budget in (30,240):
        for mode,(cache,reuse,prune) in MODES.items():
            dest=root/('%s-%s-%d'%(name,mode,budget))
            if dest.exists():
                plan,_,receipt=stage.verified_run(dest)
                expected=c.sha(prepared/'protocol.json')
                if (receipt['bindings']['protocol']!=expected or receipt['hardware']['cpus']!=sorted(os.sched_getaffinity(0))
                        or plan['parameters']['match_timeout']!=budget or plan['cache']!=cache
                        or plan.get('residual_cache',False)!=reuse or plan.get('prune_impossible',False)!=prune):
                    raise ValueError('incompatible prior result: '+str(dest))
            else:
                motion.run_batch(prepared,cache,dest,float(budget),motion.OFFSETS,True,reuse,prune)


def equivalence(reference,fresh):
    if not stage.finished(reference) or not stage.finished(fresh):return dict(verified=None,reason='incomplete full-budget comparison')
    if any('correspondences' not in row for row in (reference,fresh)):
        return dict(verified=None,reason='missing ordered correspondence evidence')
    def jobs(r):
        fields=('job','tile','depth','parent','target_digest','target_points','low','high','levels','residual')
        if any(k not in w for w in r['work'] for k in fields):return None
        return [[w[k] for k in fields] for w in r['work']]
    before,after=jobs(reference),jobs(fresh)
    if before is None or after is None:return dict(verified=None,reason='missing residual work identity')
    old=reference.get('hypotheses',[]);new=fresh.get('hypotheses',[])
    errors=[];remaining=set(range(len(new)))
    def checks(h):
        return [(v.get('id'),v.get('success'),v.get('consistent')) for v in h.get('verification',[])]
    for a in old:
        aligned=[]
        for j in remaining:
            b=new[j]
            if a['survives']!=b['survives'] or checks(a)!=checks(b):continue
            d,r=c.errors(np.asarray(a['pose']),np.asarray(b['pose']))
            if d<=.001 and r<=.01:aligned.append((d,r,j))
        if not aligned:break
        d,r,j=min(aligned);remaining.remove(j);errors.append([d,r])
    ok=(len(errors)==len(old)==len(new) and reference['decision']==fresh['decision'] and before==after
        and reference.get('correspondences',[])==fresh.get('correspondences',[]))
    return dict(verified=ok,reference_candidates=len(old),trial_candidates=len(new),paired_pose_errors=errors,
                coverage_equal=before==after,correspondences_equal=reference.get('correspondences')==fresh.get('correspondences'))


def score(study,root,prepared_maps,out,visual=None,assets=None,preparation=None):
    if set(prepared_maps)!={'weighted','combined','D'}:
        raise ValueError('all three preregistered maps are required')
    if visual is not None and set(assets or {})!=set(prepared_maps):
        raise ValueError('visual scoring requires an explicit camera asset directory for each map')
    image_cache={}
    camera.cv2.setNumThreads(1)
    _,_,manifest=repair.truths(study)
    easy=scoring.truth_for(manifest,'easy');medium=scoring.truth_for(manifest,'medium')
    study_protocol=scoring.a.read_protocol(study)
    static=scoring.read_static(study_protocol,None,None)['original']
    static_sources=(Path(study_protocol['run'])/'rescored/final/summary.json',
                    Path(study_protocol['study'])/'research_summary.json')
    sensor,sensor_receipt=scoring.sensor_capture(study,'medium')
    reference_software=None
    results={};paired_work={}
    for name,prepared in prepared_maps.items():
        protocol=c.read_json(prepared/'protocol.json')
        if (protocol['blind']!=c.sha(prepared/'blind.json') or protocol['bundle']!=c.sha(prepared/'map/bundle.json')
                or protocol['source']!=c.sha(sensor/'replay.json') or protocol['official']!=list(motion.OFFSETS)):
            raise ValueError('changed blind plan or map bundle')
        bundle=c.read_json(prepared/'map/bundle.json')
        prior=old_motion.require_sensor_map(prepared/'map',bundle)
        if bundle['group']!=name:raise ValueError('map label differs from sealed group')
        record=Path(bundle['graph_receipt'])
        graph=c.read_json(record)
        prefix='' if name=='weighted' else name+'/'
        for f in ('optimized_trajectory.tum','submaps.csv'):
            scoring.checked(record.parent,graph,prefix+f)
        for path,digest in protocol['query_files'].items():
            if c.sha(path)!=digest or sensor_receipt['files'][str(Path(path).relative_to(sensor))]!=digest:
                raise ValueError('changed query cloud or observation')
        expected=c.read_json(prepared/'blind.json')
        if expected['map']!=str(prior) or expected['bank']!=str(prepared/'map/descriptors.bin'):
            raise ValueError('blind plan map or descriptor bank mismatch')
        local={};raw={};cpu=None
        for budget in (30,240):
            for mode,(cache,reuse,prune) in MODES.items():
                batch=root/('%s-%s-%d'%(name,mode,budget))
                plan,rows,receipt=stage.verified_run(batch)
                reference_software=reference_software or receipt['software']
                if receipt['software']!=reference_software or receipt['bindings']['bundle']!=protocol['bundle']:
                    raise ValueError('inconsistent search worker or registered map')
                if receipt['bindings']['protocol']!=c.sha(prepared/'protocol.json') or [r['offset_s'] for r in rows]!=list(motion.OFFSETS):
                    raise ValueError('unbound query roster')
                expected_plan=dict(expected,queries=[q for q in expected['queries'] if q['offset_s'] in motion.OFFSETS],
                                   parameters=dict(expected['parameters'],match_timeout=budget),cache=cache,reuse_refinement=True)
                if reuse:expected_plan['residual_cache']=True
                if prune:expected_plan['prune_impossible']=True
                if expected_plan!=plan:raise ValueError('unfrozen trial '+str(batch))
                cpu=cpu or receipt['hardware']
                if receipt['hardware']!=cpu:raise ValueError('unpaired hardware within map comparison')
                folder=Path(plan['map']).parent
                stats=stage.search_report(rows,plan,folder,easy,medium,manifest['split_ns'])
                for q,row in zip(stats['official'],rows):
                    q['remaining_levels']=sum(s!='completed' for w in row.get('work',[]) for s in w['levels'])
                    q['residual_target_hits']=row.get('target_feature_hits')
                    q['residual_target_builds']=row.get('target_feature_builds')
                    q['process_peak_rss_kib']=row.get('process_peak_rss_kib')
                    q['logical_jobs']=len(row.get('work',[]))
                    q['completed_levels']=sum(state=='completed' for job in row.get('work',[]) for state in job['levels'])
                    q['refinement']={key:row.get(key) for key in ('source_builds','target_builds','source_prepare_seconds',
                                     'target_prepare_seconds','gicp_seconds')}
                    q['map_preparation_includes_root_index_prewarm']=cache=='warm'
                    survivors=[(i,np.asarray(h['pose'])) for i,h in enumerate(row.get('hypotheses',[])) if h['survives']]
                    q['surviving_place_separations']=[]
                    for (i,a),(j,b) in combinations(survivors,2):
                        distance,angle=c.errors(a,b)
                        q['surviving_place_separations'].append(dict(places=[i,j],translation_m=distance,rotation_deg=angle))
                    q['proved_levels']=sum(s.startswith('proof:') for w in row.get('work',[]) for s in w.get('feature_work',[]))
                checks=[q['certification'] for q in stats['official']]
                eligibility=certify(stats['map_holdout_p95'] if stats['map_usable'] else None,static['eligible'],
                                    [None if value=='UNSCORABLE' else value=='CORRECT' for value in checks],static.get('successes'))
                local[mode+'-'+str(budget)]=dict(hardware=cpu,receipt=c.sha(batch/'receipt.json'),stats=stats,
                         certification=eligibility,completed_in_budget=sum(stage.finished(r) for r in rows),
                         descriptor_prewarm=cache=='warm',residual_cache_scope=('map' if cache=='warm' else 'query') if reuse else 'off',
                         descriptor_bank_preparation_seconds=bundle['index_prepare_seconds'])
                if visual is not None:
                    file=visual/batch.name/'visual.json'
                    v=camera.verified_report(study,assets[name],batch,c.read_json(file),image_cache,(plan,rows,receipt))
                    local[mode+'-'+str(budget)]['visual']=dict(report=c.sha(file),asset=v['asset'],bag=v['bag'],
                            preparation_s=v['preparation_s'],
                            results=[{k:r[k] for k in ('offset_s','geometric','visual','visual_resolved','asset_valid','verification_s')}
                                     for r in v['results']])
                if budget==240:raw[mode]=rows
        if preparation is not None:
            for cache in ('cold','warm'):
                batch=root/(name+'-base-'+cache+'-240')
                measured=preparation_profile(preparation/name,cache,batch,c.read_json(batch/'receipt.json'))
                for budget in (30,240):
                    for mode,(setting,_,_) in MODES.items():
                        if setting==cache:local[mode+'-'+str(budget)]['paired_root_preparation_profile']=measured
        for mode in raw:
            base='base-'+MODES[mode][0]
            local[mode+'-240']['equivalence']=[equivalence(x,y) for x,y in zip(raw[base],raw[mode])]
        # Map loading is a one-time operation per four-query worker. Compare one
        # measurement from each run, without counting it four times.
        for budget in (30,240):
            for family in ('base','reuse'):
                cold=local['%s-cold-%d'%(family,budget)]['stats']['official'][0]
                warm=local['%s-warm-%d'%(family,budget)]['stats']['official'][0]
                local['%s-warm-%d'%(family,budget)]['paired_map_preparation_difference_seconds']=(
                    warm['map_preparation_seconds']-cold['map_preparation_seconds'])
        paired_work[name]={}
        for ref,trial in [('base-cold','reuse-cold'),('base-warm','reuse-warm'),('reuse-warm','prune-warm'),
                          ('base-cold','base-warm'),('reuse-cold','reuse-warm')]:
            compared=[equivalence(a,b) for a,b in zip(raw[ref],raw[trial])]
            pairs=[(a,b) for a,b in zip(raw[ref],raw[trial]) if stage.finished(a) and stage.finished(b)]
            measured={}
            for index,mode in enumerate((ref,trial)):
                samples=[pair[index] for pair in pairs]
                measured[mode]=dict(search_seconds=sum(r['search_seconds'] for r in samples),
                                    residual_builds=sum(r['target_feature_builds'] for r in samples),
                                    residual_hits=sum(r['target_feature_hits'] for r in samples),
                                    peak_process_kib=max((r['process_peak_rss_kib'] for r in samples),default=None))
            paired_work[name][ref+'_vs_'+trial]=dict(complete_offsets=[a['offset_s'] for a,b in pairs],modes=measured,
                    equivalent=[v['verified'] for v in compared])
        results[name]=local
    c.new_dir(out);c.write_json(out/'score.json',dict(maps=results,paired_full_budget_work=paired_work,original_static=static,
        static_source_sha256={str(path):study_protocol['dependencies'][str(path)] for path in static_sources},
        independent_motion_holdout=None,independent_static=None,
        known_controls={'regression':[65,85,155],'reason':'previously inspected; excluded from blind assessment'}))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage',choices=('matrix','profile','score'));p.add_argument('--root',type=Path,required=True)
    p.add_argument('--study',type=Path);p.add_argument('--out',type=Path);p.add_argument('--visual',type=Path)
    p.add_argument('--map',action='append',required=True,metavar='NAME=PREPARED')
    p.add_argument('--asset',action='append',default=[],metavar='NAME=CAMERA_ASSET')
    p.add_argument('--preparation',type=Path,help='directory containing the paired map-only profiles')
    args=p.parse_args();maps={k:Path(v).resolve() for k,v in (s.split('=',1) for s in args.map)}
    if args.stage=='matrix':
        for name,prepared in maps.items():matrix(name,prepared,args.root.resolve())
    elif args.stage=='profile':
        for name,prepared in maps.items():profile_preparation(name,prepared,args.root.resolve(),args.out.resolve()/name)
    else:score(args.study.resolve(),args.root.resolve(),maps,args.out.resolve(),args.visual,
               {k:Path(v).resolve() for k,v in (s.split('=',1) for s in args.asset)},args.preparation)
