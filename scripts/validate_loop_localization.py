#!/usr/bin/python3
"""Execute named native cases and independently score labelled mapping/localization replays."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import ncd_common as common
from validation_metrics import (accuracy_by_epoch, accuracy_result, coverage_result, epochs, graph_integrity,
                                mapping_reference, pose_leaks, pose_validity_metrics, scenario_result,
                                state_metrics, verdict)

ROOT=Path(__file__).resolve().parents[1]
WRAPPER=ROOT/'src/sa_livo/tests/run_ros_test.py'
CASES={
    'tracking_quality_test': ('unit','real', 'EachCriticalSignalAlone LowVisualHealthyLio InvalidStateOrRollback QualityRecoveryNeedsFramesAndDuration DuplicateStampCriticalRevokesValidity TransientFailureRecovery RecoveryBadFrame CrossedResidualThresholds ObservationTimers'),
    'estimation_result_test': ('unit','real','FusionOkSolveFailed SuccessThenNoUpdateAndReset LegacyUpdateFailure FiniteIterationLimit LaterIterationFailure HealthyLegacyUpdate'),
    'relocalization_lifecycle_test': ('unit','injected_matcher','InconsistentAnchorEstimates MovingQueryIndependentRecovery UnconfirmedRecoveriesConsumeAttempts StaleGenerationDiscarded TimeoutCancelAndLateCompletion RecoveryNeedsFramesAndDuration'),
    'localization_runtime_test': ('integration','real','ImuInputAdmission ImuAtomicCommit ImuPositiveContinuity ImuBrokenSegment ProtectedOutputs InvalidateGeneration RecoverFreshGeneration PublishInvalidationRace ProducerEvidence RecoveryBlocksPose CriticalQualityBlocksEveryPoseOutput ProcessedProgressPublished'),
    'loop_pipeline_test': ('integration','real','GeometryDirectionAndDegeneracy RealPgoCommitAndRollback RawStateAndCorrectedOutput TemporalExclusionAndConsistency ObservableCorrectLoop RepeatedRoomsFalseLoop SparseObservableLoop BackendOptimizationFailureRollback LoopCheckersDetectWrongResults'),
    'relocalization_pipeline_test': ('integration','real','KnownPoseRealRecovery AmbiguousAndUnobservableRejected FreshVerificationScans ExtrinsicRecoveryAndFixedMap MetadataRejection RelocalizationCheckersDetectWrongResults SparseKnownPoseRecovery DelayedTrackingAndActualStall')
}
REGISTRY={name:dict(id=name,level=level,implementation=implementation,binary=binary)
          for binary,(level,implementation,names) in CASES.items() for name in names.split()}
for name in ('ExportToLocalizationReplay','RepeatedStructureReplay','CorridorReplay','HealthyLowLightReplay','ClockResetReplay'):
    REGISTRY[name]=dict(id=name,level='replay',implementation='real',binary='fastlivo_mapping')


def manifest_issues(manifest):
    records=manifest.get('cases',[])
    if Counter(r.get('id') for r in records)!=Counter(REGISTRY.keys()):
        return ['case roster differs from registered cases']
    return [r['id'] for r in records if any(r.get(k)!=v for k,v in REGISTRY[r['id']].items())]


def binary_path(binary,build,workspace):
    paths=(Path(workspace)/'devel/lib/sa_livo'/binary, Path(build)/'devel/lib/sa_livo'/binary)
    return next((p for p in paths if p.is_file() and os.access(p,os.X_OK)),None)


def execute_case(case,build,workspace,output):
    record=dict(case,executed=False,case_completed=False)
    binary=binary_path(case['binary'],build,workspace)
    if binary is None:
        return dict(record,**verdict('BLOCKED','executable unavailable'))
    command=[str(binary),'--case',case['id']]
    if case['binary'] not in ('tracking_quality_test','relocalization_lifecycle_test'):
        command=[sys.executable,str(WRAPPER),'--timeout','180','--',*command]
    output.mkdir(parents=True,exist_ok=False)
    env=dict(os.environ,SA_LIVO_TEST_OUTPUT=str(output))
    try:
        result=subprocess.run(command,env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=210)
    except (OSError,subprocess.TimeoutExpired) as exc:
        return dict(record,**verdict('BLOCKED',str(exc)))
    (output/'process.log').write_text(result.stdout)
    replies=[]
    for line in result.stdout.splitlines():
        try: row=json.loads(line)
        except ValueError: continue
        if isinstance(row,dict) and row.get('id')==case['id']: replies.append(row)
    complete=len(replies)==1 and replies[0].get('status') in ('PASS','FAIL')
    passed=complete and replies[0]['status']=='PASS' and result.returncode==0
    return dict(case,executed=True,case_completed=complete,returncode=result.returncode,
                status='PASS' if passed else 'FAIL',reason='native case result' if complete else 'incomplete native case')


def read_events(path):
    rows=[]
    damaged=False
    if path.is_file():
        for line in path.read_text(errors='replace').splitlines():
            try:
                event=json.loads(line)
                if not isinstance(event,dict) or 'kind' not in event: raise ValueError()
                rows.append(event)
            except ValueError: damaged=True
    return rows,damaged


def safe_json(value):
    if isinstance(value,float) and not math.isfinite(value): return str(value)
    if isinstance(value,dict): return {k:safe_json(v) for k,v in value.items()}
    if isinstance(value,list): return [safe_json(v) for v in value]
    return value


def replay_accuracy(settings, events, ledger):
    import numpy as np
    # Tie a received pose to the producer epoch even if ROS delivered the
    # progress callback for that epoch after the pose callback.
    identity = ('session', 'topic', 'source_ns', 'digest')
    published = {tuple(row.get(k) for k in identity): row['epoch'] for row in ledger
                 if row.get('kind') == 'publish' and 'epoch' in row}
    bound = []
    for event in events:
        epoch = published.get(tuple(event.get(k) for k in identity))
        bound.append(dict(event, epoch=epoch) if event['kind'] == 'pose' and epoch is not None else event)
    observed = {ep for ep, event in epochs(bound) if event['kind'] in ('pose', 'status')}
    def trajectories(key):
        files = settings.get(key)
        if isinstance(files, str) and len(observed) == 1:
            files = {next(iter(observed)): files}
        if not isinstance(files, dict):
            raise ValueError('expected a reference and baseline for each sensor epoch')
        return {int(ep): np.loadtxt(path, ndmin=2).tolist() for ep, path in files.items()}
    try:
        return accuracy_by_epoch(bound, trajectories('reference_trajectory'), trajectories('baseline_trajectory'),
                                 settings.get('max_rmse_m', .2), observed)
    except (OSError, TypeError, ValueError) as exc:
        return verdict('BLOCKED', str(exc))


def execute_replay(case,manifest,output):
    s=manifest.get('scenarios',{}).get(case['id'],{}).copy()
    result=dict(case,status='BLOCKED',executed=False,case_completed=False)
    for key in ('bag','sensor_params','camera_params','calibration'):
        if not s.get(key) or not Path(s[key]).is_file():
            return dict(result,reason='missing '+key)
        s[key]=str(Path(s[key]).resolve())
    if not s.get('calibration_id') or not binary_path('fastlivo_mapping',ROOT/'build',ROOT):
        return dict(result,reason='missing mapper or calibration identity')
    for key in ('mapping_bag', 'loop_profile_file', 'localization_overrides'):
        if key in s:
            path = Path(s[key]).resolve()
            if not path.is_file():
                return dict(result, reason='missing '+key)
            s[key] = str(path)
    output=output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    request=output/'request.json'
    common.write_json(request,dict(output=str(output),settings=s))
    result['executed']=True
    timeout=2*s.get('timeout',900)+90
    try:
        command=[sys.executable,str(WRAPPER),'--timeout',str(timeout),'--',sys.executable,
                 str(ROOT/'scripts/validation_replay_worker.py'),str(request)]
        p=subprocess.run(command,capture_output=True,text=True,timeout=timeout+20)
        (output/'worker.log').write_text((p.stdout or '')+(p.stderr or ''))
        worker=common.read_json(output/'worker_result.json')
    except (OSError,ValueError,subprocess.TimeoutExpired) as exc:
        return dict(result,reason=str(exc))
    events,damaged=read_events(output/'localization_events.jsonl')
    ledger,bad_ledger=read_events(output/'localization/pose_validity.jsonl')
    validity=pose_validity_metrics(events,ledger)
    reference=mapping_reference(s,worker)
    graph=graph_integrity(output,reference)
    checks=[validity,graph]
    result.update(pose_validity=validity,graph_integrity=graph)
    if case['id']!='ExportToLocalizationReplay':
        labels=s.get('labels',{})
        if isinstance(labels,str): labels=common.read_json(labels)
        scenario=scenario_result(case['id'],labels,events,output,reference)
        checks.append(scenario)
        result['scenario']=scenario
    if 'reference_trajectory' in s or 'baseline_trajectory' in s:
        metric=replay_accuracy(s,events,ledger)
        checks.append(metric)
        result['accuracy']=metric
    if not events or damaged or bad_ledger or p.returncode or worker.get('status')!='PASS':
        checks.append(verdict('BLOCKED',worker.get('reason','incomplete replay evidence')))
    if case['id']=='ExportToLocalizationReplay' and not any(e.get('topic')=='/localization/pose' for e in events):
        checks.append(verdict('BLOCKED','no recovered map pose observed'))
    result['case_completed']=worker.get('status')=='PASS' and p.returncode==0
    result['status']=overall([r['status'] for r in checks])
    result['reason']='; '.join(r['reason'] for r in checks if r['status']!='PASS') or 'replay checks passed'
    return safe_json(result)


def overall(statuses):
    return 'FAIL' if 'FAIL' in statuses else ('PASS' if statuses and all(s=='PASS' for s in statuses) else 'BLOCKED')


def summarize(records):
    selected=overall([r.get('status','BLOCKED') for r in records])
    indexed={r.get('id'):r for r in records}
    valid_records=(len(indexed)==len(records) and all(
        k in REGISTRY and all(r.get(field)==value for field,value in REGISTRY[k].items())
        for k,r in indexed.items()))
    delivered=(valid_records and set(indexed)==set(REGISTRY) and
               all(r.get('executed') and r.get('case_completed') for r in records))
    algorithm=selected if delivered or selected=='FAIL' else 'BLOCKED'
    if not valid_records and algorithm=='PASS': algorithm='BLOCKED'
    return dict(selected_status=selected,g1_acceptance='PASS' if delivered else 'BLOCKED',
                algorithm_acceptance=algorithm,results=records,
                exit_code={'PASS':0,'FAIL':1,'BLOCKED':2}[selected if valid_records else 'BLOCKED'])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--level',choices=['unit','integration','replay','all'],default='all')
    p.add_argument('--case',choices=sorted(REGISTRY),help='run one registered case')
    p.add_argument('--manifest',type=Path,default=ROOT/'validation/loop_localization/cases.json')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--build',type=Path,default=ROOT/'build')
    a=p.parse_args()
    try:
        manifest=common.read_json(a.manifest)
        issues=manifest_issues(manifest)
        if issues: p.error(str(issues))
        output=a.output.resolve()
        common.new_dir(output)
        results=[]
        for case in REGISTRY.values():
            if a.case and case['id']!=a.case: continue
            if a.level not in ('all',case['level']): continue
            target=output/case['id']
            results.append(execute_replay(case,manifest,target) if case['level']=='replay' else
                           execute_case(case,a.build,ROOT,target))
        report=summarize(results)
        common.write_json(output/'summary.json',report)
        return report['exit_code']
    except (ValueError,OSError) as exc: p.error(str(exc))


if __name__=='__main__':
    sys.exit(main())
