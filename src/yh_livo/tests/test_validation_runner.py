import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import validate_loop_localization as runner


def passed(level=None):
    return [dict(case, status='PASS', executed=True, case_completed=True) for case in runner.REGISTRY.values()
            if level is None or case['level'] == level]


class ContractTests(unittest.TestCase):
    def test_MissingPrerequisite(self):
        with tempfile.TemporaryDirectory() as temporary:
            case = runner.REGISTRY['FusionOkSolveFailed']
            result = runner.execute_case(case, Path(temporary)/'build', Path(temporary), Path(temporary)/'result')
            self.assertEqual(result['status'], 'BLOCKED')
            self.assertEqual(runner.summarize([result])['exit_code'], 2)

    def test_MixedResultsFail(self):
        records = passed('unit')
        records[0]['status'] = 'FAIL'
        records[1]['status'] = 'BLOCKED'
        summary = runner.summarize(records)
        self.assertEqual(summary['exit_code'], 1)
        self.assertEqual(summary['algorithm_acceptance'], 'FAIL')

    def test_MockDoesNotSatisfyRealCase(self):
        records = passed()
        item = next(r for r in records if r['id'] == 'KnownPoseRealRecovery')
        item['implementation'] = 'mock'
        self.assertNotEqual(runner.summarize(records)['algorithm_acceptance'], 'PASS')

    def test_DetectInvalidPoseLeak(self):
        events = [dict(kind='status', source_stamp=1., valid=False),
                  dict(kind='pose', source_stamp=1., topic='/localization/pose', pose=[0,0,0,0,0,0,1])]
        self.assertEqual(len(runner.pose_leaks(events)), 1)
        events[0]['valid'] = True
        self.assertFalse(runner.pose_leaks(events))
        events[1]['pose'][0] = float('nan')
        self.assertEqual(len(runner.pose_leaks(events)), 1)
        self.assertEqual(len(runner.pose_leaks(events[1:])), 1)

    def test_PreserveAlgorithmFailure(self):
        records = passed()
        item = next(r for r in records if r['id'] == 'RepeatedRoomsFalseLoop')
        item.update(status='FAIL', reason='wrong_acceptances=2')
        summary = runner.summarize(records)
        self.assertEqual(summary['algorithm_acceptance'], 'FAIL')
        self.assertEqual(summary['exit_code'], 1)
        self.assertEqual(summary['g1_acceptance'], 'PASS')
        self.assertEqual(next(r for r in summary['results'] if r['id'] == item['id'])['reason'], 'wrong_acceptances=2')

    def test_MissingReferenceBlocksAccuracy(self):
        self.assertEqual(runner.accuracy_result([], None, None, None)['status'], 'BLOCKED')

    def test_UnitOnlyIsNotAlgorithmPass(self):
        summary = runner.summarize(passed('unit'))
        self.assertEqual(summary['exit_code'], 0)
        self.assertEqual(summary['selected_status'], 'PASS')
        self.assertEqual(summary['algorithm_acceptance'], 'BLOCKED')

    def test_RunnerBoundaryCases(self):
        self.assertEqual(runner.summarize([])['exit_code'], 2)
        manifest = json.loads((ROOT / 'validation/loop_localization/cases.json').read_text())
        self.assertFalse(runner.manifest_issues(manifest))
        missing = copy.deepcopy(manifest); missing['cases'].pop()
        self.assertTrue(runner.manifest_issues(missing))
        forged = copy.deepcopy(manifest); forged['cases'][0]['implementation'] = 'mock'
        self.assertTrue(runner.manifest_issues(forged))
        duplicate = copy.deepcopy(manifest); duplicate['cases'].append(duplicate['cases'][0])
        self.assertTrue(runner.manifest_issues(duplicate))
        with tempfile.TemporaryDirectory(prefix='sa livo spaces ') as temporary:
            output = Path(temporary) / 'existing'; output.mkdir(); (output / 'keep').write_text('keep')
            result = subprocess.run([sys.executable, str(ROOT/'scripts/validate_loop_localization.py'),
                '--level','unit','--manifest',str(ROOT/'validation/loop_localization/cases.json'),
                '--output',str(output)], capture_output=True)
            self.assertEqual(result.returncode, 2);self.assertEqual((output/'keep').read_text(),'keep')
            calls=[]
            def invoke(command, **kwargs):
                calls.append((command,kwargs))
                return subprocess.CompletedProcess(command,0,'{"id":"EachCriticalSignalAlone","status":"PASS"}\n','')
            binary=Path(temporary)/'devel/lib/yh_livo';binary.mkdir(parents=True)
            fake=binary/'tracking_quality_test';fake.write_text('not executed');fake.chmod(0o700)
            with patch.object(runner.subprocess,'run',side_effect=invoke):
                result=runner.execute_case(runner.REGISTRY['EachCriticalSignalAlone'],Path(temporary)/'build',Path(temporary),Path(temporary)/'case')
            self.assertEqual(result['status'],'PASS');self.assertIsInstance(calls[0][0],list)
            self.assertFalse(calls[0][1].get('shell',False))
            self.assertIn(str(fake),calls[0][0])

    def test_AccuracyMetrics(self):
        # Metric trajectory with non-collinear support, transformed rigidly.
        reference=[[float(i),float(i),float((i*i)%7),float(i%3),0,0,0,1] for i in range(20)]
        estimate=[[r[0],-r[2]+10,r[1]-4,r[3]+2,0,0,2**-.5,2**-.5] for r in reference]
        result=runner.accuracy_result(estimate,reference,estimate,.2)
        self.assertEqual(result['status'],'PASS');self.assertLess(result['ate_rmse_m'],1e-7)
        scaled=copy.deepcopy(estimate)
        for r in scaled:r[1:4]=[v*2 for v in r[1:4]]
        self.assertEqual(runner.accuracy_result(scaled,reference,estimate,.2)['status'],'FAIL')
        bent=copy.deepcopy(estimate);bent[-1][1]+=3
        self.assertEqual(runner.accuracy_result(bent,reference,estimate,.2)['status'],'FAIL')
        self.assertEqual(runner.accuracy_result(estimate[:5],reference,estimate,.2)['status'],'FAIL')

    def test_ReplayPlanAndMissingInputs(self):
        with tempfile.TemporaryDirectory() as temporary:
            case=runner.REGISTRY['ExportToLocalizationReplay']
            result=runner.execute_replay(case,{},Path(temporary))
            self.assertEqual(result['status'],'BLOCKED')
            self.assertFalse(result['executed'])

    def test_CrashDoesNotPassDelivery(self):
        records=passed();record=next(r for r in records if r['id']=='ObservableCorrectLoop')
        record.update(status='FAIL',case_completed=False,reason='process crashed')
        self.assertNotEqual(runner.summarize(records)['g1_acceptance'],'PASS')

    def test_ClockEpochsDoNotMix(self):
        events=[dict(kind='status',source_stamp=15.,valid=True,wall=1.),
                dict(kind='status',source_stamp=100.,valid=False,wall=2.),
                dict(kind='status',source_stamp=10.,valid=False,wall=3.),
                dict(kind='pose',source_stamp=16.,topic='/localization/pose',pose=[0,0,0,0,0,0,1],wall=4.)]
        self.assertEqual(len(runner.pose_leaks(events)),1)

    def test_TimeCoverageGate(self):
        self.assertEqual(runner.coverage_result(.001,1.)['status'],'FAIL')
        self.assertEqual(runner.coverage_result(1.,None)['status'],'BLOCKED')
        self.assertEqual(runner.coverage_result(.96,1.)['status'],'PASS')
        events=[]
        for i in range(10):
            events.extend([dict(kind='status',source_stamp=float(i),wall=float(i),valid=True),
                           dict(kind='status',source_stamp=i+.001,wall=i+.001,valid=False)])
        measured=runner.state_metrics(events,0.,10.)['valid_time_coverage']
        self.assertAlmostEqual(measured,.001)
        self.assertEqual(runner.coverage_result(measured,1.)['status'],'FAIL')
        one_epoch=[dict(kind='status',source_stamp=10.,wall=1.,valid=True,epoch=0)]
        self.assertAlmostEqual(runner.state_metrics(one_epoch,10.,100.,{0:(10.,100.),1:(10.,100.)})['valid_time_coverage'],.5)

    def test_AccuracyKeepsEpochIdentity(self):
        events=[];references={};baselines={}
        for epoch,start in ((0,10.),(1,0.)):
            rows=[[start+i,float(i),float(i*i),0.,0,0,0,1] for i in range(3)]
            references[epoch]=baselines[epoch]=rows
            events.append(dict(kind='status',source_stamp=start,wall=epoch*10.,valid=True,epoch=epoch))
            events.extend(dict(kind='pose',source_stamp=r[0],wall=epoch*10+i+.1,epoch=epoch,topic='/localization/pose',pose=r[1:]) for i,r in enumerate(rows))
        self.assertEqual(runner.accuracy_by_epoch(events,references,baselines,.2,{0:(10.,12.),1:(0.,2.)})['status'],'PASS')
        self.assertEqual(runner.accuracy_by_epoch(events,{0:references[0]},baselines,.2,{0:(10.,12.),1:(0.,2.)})['status'],'BLOCKED')

    def test_ScenarioRequiresIndependentLabels(self):
        for name in ('RepeatedStructureReplay','CorridorReplay','HealthyLowLightReplay','ClockResetReplay'):
            result=runner.scenario_result(name,{},[],None)
            self.assertEqual(result['status'],'BLOCKED')

    def test_ScenarioMetricsDetectWrongAcceptance(self):
        name='RepeatedStructureReplay'
        labels=dict(schema_version=1,scenario=name,provenance='independent synthetic truth',reference_frame='imu',expected_recovery='reject',intervals=[dict(start=1.,end=3.)])
        events=[dict(kind='status',source_stamp=1.,wall=1.,valid=False,state='RELOCALIZING',attempt_id=1),
                dict(kind='status',source_stamp=3.,wall=3.,valid=False,state='WAIT_STATIONARY',attempt_id=1)]
        reference=[[1.,0,0,0,0,0,0,1],[2.,30,0,0,0,0,0,1],[3.,31,0,0,0,0,0,1]]
        with tempfile.TemporaryDirectory() as temporary:
            out=Path(temporary);mapping=out/'mapping';mapping.mkdir()
            (mapping/'submaps.csv').write_text('id,timestamp\n0,1\n1,2\n')
            (mapping/'loops.csv').write_text('source,target\n1,0\n')
            edges=mapping/'graph_edges.csv'
            edges.write_text('a,b,loop,tx,ty,tz,qx,qy,qz,qw\n0,1,1,0,0,0,0,0,0,1\n')
            result=runner.scenario_result(name,labels,events,out,reference)
            self.assertEqual(result['status'],'FAIL');self.assertEqual(result['wrong_acceptances'],1)
            self.assertEqual(result['accepted_edges'],1);self.assertEqual(result['evaluated_candidates'],1)
            edges.write_text('a,b,loop,tx,ty,tz,qx,qy,qz,qw\n0,1,1,30,0,0,0,0,0,1\n')
            self.assertEqual(runner.scenario_result(name,labels,events,out,reference)['status'],'PASS')

    def test_RejectionIntervalsNeedEvidence(self):
        # Production status uses the last tracking-quality stamp. Before the
        # first committed recovery it can remain zero throughout a rejected
        # attempt; wall time must not be invented as sensor-time evidence.
        startup=[dict(kind='status',source_stamp=0.,wall=float(i),valid=False,
                      state=state,attempt_id=1) for i,state in enumerate(
                      ('WAIT_SENSOR','RELOCALIZING','WAIT_STATIONARY'))]
        for name in ('CorridorReplay','RepeatedStructureReplay'):
            missing_time=dict(schema_version=1,scenario=name,provenance='production pre-tracking status semantics',
                expected_tracking_valid=False,expected_recovery='reject',reference_frame='imu',
                intervals=[dict(epoch=0,start=946687268.9,end=946687271.9)])
            result=runner.scenario_result(name,missing_time,startup,None)
            self.assertEqual(result['status'],'BLOCKED')
            self.assertIn('time',result['reason'])
        # The independent progress topic carries processed packet time even
        # while quality.source_stamp remains zero. No wall-clock inference.
        progress=[dict(kind='status',source_stamp=946687268.9+i,wall=float(i),epoch=0,
                       time_source='processed_sensor',valid=False,state='WAIT_STATIONARY',attempt_id=1)
                  for i in range(4)]
        labels=dict(schema_version=1,scenario='CorridorReplay',provenance='independent test labels',
                    expected_tracking_valid=False,intervals=[dict(epoch=0,start=946687268.9,end=946687271.9)])
        self.assertEqual(runner.scenario_result('CorridorReplay',labels,startup+progress,None)['status'],'PASS')
        labels=dict(schema_version=1,scenario='CorridorReplay',provenance='independent labels',
            expected_tracking_valid=False,intervals=[dict(start=1.,end=2.),dict(start=5.,end=6.)])
        events=[dict(kind='status',source_stamp=1.,wall=1.,valid=False),dict(kind='status',source_stamp=4.,wall=4.,valid=True)]
        self.assertEqual(runner.scenario_result('CorridorReplay',labels,events,None)['status'],'FAIL')
        events[-1]['valid']=False
        self.assertEqual(runner.scenario_result('CorridorReplay',labels,events,None)['status'],'BLOCKED')
        events.append(dict(kind='status',source_stamp=6.,wall=6.,valid=False))
        self.assertEqual(runner.scenario_result('CorridorReplay',labels,events,None)['status'],'PASS')


class ValidityRegression(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.output = Path(directory.name)
        self.mapping = self.output / 'mapping'
        self.mapping.mkdir()
        (self.mapping / 'submaps.csv').write_text('id,timestamp\n0,10\n1,11\n')
        (self.mapping / 'loops.csv').write_text('source,target\n1,0\n')
        self.reference = [[10.,0,0,0,0,0,0,1], [11.,1,0,0,0,0,0,1], [12.,2,0,0,0,0,0,1]]
        self.labels = dict(schema_version=1, scenario='RepeatedStructureReplay', provenance='test',
                           reference_frame='imu', expected_recovery='reject', intervals=[dict(start=10., end=12.)])
        self.events = [dict(kind='status', source_stamp=10., valid=False, state='RELOCALIZING', attempt_id=4),
                       dict(kind='status', source_stamp=12., valid=False, state='WAIT_STATIONARY', attempt_id=4)]

    def graph(self, *rows):
        (self.mapping / 'graph_edges.csv').write_text(
            'a,b,loop,tx,ty,tz,qx,qy,qz,qw\n' + ''.join(row + '\n' for row in rows))

    def evaluate(self, reference, labels=None):
        return runner.scenario_result('RepeatedStructureReplay', self.labels if labels is None else labels,
                                      self.events, self.output, reference)

    def run_replay(self, name, worker, prepare):
        input_file = self.output / 'fixture'
        input_file.touch()
        settings = dict(bag=str(input_file), calibration=str(input_file), sensor_params=str(input_file),
                        camera_params=str(input_file), calibration_id='synthetic')

        def complete(command, **kwargs):
            with Path(command[-1]).open() as stream:
                output = Path(json.load(stream)['output'])
            prepare(output)
            (output/'worker_result.json').write_text(json.dumps(worker))
            return subprocess.CompletedProcess(command, 0, '', '')

        with patch.object(runner, 'binary_path', return_value=input_file), patch.object(
                runner.subprocess, 'run', side_effect=complete):
            return runner.execute_replay(runner.REGISTRY[name], {'scenarios': {name: settings}},
                                         self.output/'entrypoint')

    def test_edge_invalid(self):
        for row in ('0,1,1,nan,0,0,0,0,0,1', '0,1,1,inf,0,0,0,0,0,1',
                    '0,1,1,1,0,0,0,0,0,0', '0,1,1,1,0,0,0,0,0,2',
                    '0,1,1,1,0,0,0,nan,0,1', '0,2,1,1,0,0,0,0,0,1',
                    '1,1,1,0,0,0,0,0,0,1', '0,1,broken,1,0,0,0,0,0,1'):
            with self.subTest(row=row):
                self.graph('0,1,1,1,0,0,0,0,0,1', row)
                for reference, labels in ((self.reference, self.labels), (None, {})):
                    result = self.evaluate(reference, labels)
                    self.assertEqual(result['status'], 'FAIL')
                    self.assertIn(row, result['invalid_rows'][0]['raw'])
                    self.assertEqual(result['invalid_rows'][0]['line'], 3)
        self.graph('0,1,1,1,0,0,0,0,0')
        result = self.evaluate(None, {})
        self.assertEqual((result['accepted_edges'], result['wrong_acceptances']), (1, 1))
        graph = self.mapping/'graph_edges.csv'
        graph.write_bytes(b'a,b,loop,tx,ty,tz,qx,qy,qz,qw\n'
                          b'0,1,1,nan,0,0,0,0,0,1\n'
                          b'0,1,1,\xff,0,0,0,0,0,1\n'
                          b'0,1,1,1,0,0,0,0,0,1\n')
        result = self.evaluate(self.reference)
        self.assertEqual((result['status'],result['accepted_edges'],result['compared_edges']), ('FAIL',3,1))
        self.assertEqual([row['line'] for row in result['invalid_rows']], [2,3])

        def prepare(output):
            (output/'mapping').mkdir()
            (output/'mapping'/'submaps.csv').write_text('id,timestamp\n0,10\n1,11\n')
            (output/'mapping'/'graph_edges.csv').write_text(
                'a,b,loop,tx,ty,tz,qx,qy,qz,qw\n0,1,1,nan,0,0,0,0,0,1\n')

        entered = self.run_replay('RepeatedStructureReplay', {'status': 'BLOCKED'}, prepare)
        self.assertEqual(entered['status'], 'FAIL')
        self.assertEqual(entered['graph_integrity']['wrong_acceptances'], 1)

    def test_edge_truth(self):
        self.graph('0,1,1,1,0,0,0,0,0,-1')
        self.assertEqual(self.evaluate(self.reference)['status'], 'PASS')
        self.graph('0,1,1,-1,0,0,0,0,0,1', '0,1,1,1,0,0,0,0,1,0')
        result = self.evaluate(self.reference)
        self.assertEqual((result['status'], result['accepted_edges'], result['wrong_acceptances']), ('FAIL', 2, 2))
        half = math.radians(3.) / 2
        self.graph(f'0,1,1,1.2,0,0,0,0,{math.sin(half):.17g},{math.cos(half):.17g}')
        self.assertEqual(self.evaluate(self.reference[:2])['status'], 'PASS')
        near_boundary = [list(row) for row in self.reference[:2]]
        near_boundary[0][0] += .02
        self.graph('0,1,1,2,0,0,0,0,0,1')
        self.assertEqual(self.evaluate(near_boundary)['status'], 'FAIL')

    def test_edge_no_reference(self):
        self.graph('0,1,1,1,0,0,0,0,0,1')
        result = self.evaluate(None)
        self.assertEqual(result['status'], 'BLOCKED')
        self.assertEqual(result.get('accepted_edges'), 1)
        self.assertIsNone(result.get('wrong_per_accepted'))
        reference = self.output/'truth.tum'
        reference.write_text('10 0 0 0 0 0 0 1\n11 1 0 0 0 0 0 1\n12 2 0 0 0 0 0 1\n')
        settings = dict(calibration_id='sensor', reference_trajectory=str(reference))
        worker = dict(bag_sha256='localization', mapping_bag_sha256='mapping', calibration_sha256='calib',
                      sensor_params_sha256='sensor-config', camera_params_sha256='camera-config',
                      mapping_sensor_intervals=[dict(epoch=0,start=10.,end=12.)])
        self.assertIsNone(runner.mapping_reference(settings, worker))
        binding = dict(bag_sha256='mapping', calibration_sha256='calib', calibration_id='sensor',
                       reference_frame='imu',time_domain='imu_header',
                       sensor_params_sha256='sensor-config', camera_params_sha256='camera-config',
                       segments=[dict(epoch=0,start=10.,end=12.,trajectory=str(reference))])
        settings['mapping_reference'] = binding
        self.assertEqual(len(runner.mapping_reference(settings, worker)['segments']), 1)
        binding['camera_params_sha256'] = 'modified-camera-config'
        self.assertIsNone(runner.mapping_reference(settings, worker))
        binding['camera_params_sha256'] = 'camera-config'
        binding['segments'][0]['epoch'] = 1
        self.assertIsNone(runner.mapping_reference(settings, worker))
        worker['mapping_sensor_intervals'].append(dict(epoch=1,start=10.,end=12.))
        ambiguous = runner.mapping_reference(settings, worker)
        self.assertEqual(self.evaluate(ambiguous)['status'], 'BLOCKED')
        cross_epoch = self.evaluate(dict(intervals={0:(9.,10.25), 1:(10.75,12.)}, segments={}))
        self.assertEqual(cross_epoch['status'], 'FAIL')
        self.assertIn('crosses', cross_epoch['invalid_rows'][0]['reason'])
        self.graph()
        result = self.evaluate(None)
        self.assertEqual((result['status'], result['accepted_edges'], result['wrong_per_accepted']), ('PASS', 0, None))

    def test_coverage_compat(self):
        self.assertEqual(runner.coverage_result(.76, .8)['status'], 'PASS')
        self.assertEqual(runner.coverage_result(.759, .8)['status'], 'FAIL')

    def causal_result(self, events, metadata):
        # Use the former evaluator on the original implementation so RED
        # observes both wrong same-stamp classifications.
        evaluate = getattr(runner, 'pose_validity_metrics', None)
        if evaluate is None:
            return 'FAIL' if runner.pose_leaks(events) else 'PASS'
        return evaluate(events, metadata)['status']

    def causal_fixture(self, valid=True, later=False):
        context = dict(session='mapper', epoch=0, state_seq=1, generation=1, base_ns=10_000_000_000,
                       valid=valid, continuous=True, pending=False)
        publication = dict(context, kind='publish', publication_id=1, stream_seq=1,
                           topic='/localization/pose', source_ns=10_000_000_000,
                           digest='e'*64, output='estimate')
        ledger = [dict(kind='begin', session='mapper', version=2),
                  dict(context, kind='state'), publication,
                  dict(context, kind='state', valid=later, state_seq=2),
                  dict(kind='end', session='mapper', publications=1)]
        pose = dict(kind='pose', source_stamp=10., topic=publication['topic'],
                    pose=[0,0,0,0,0,0,1], session='mapper', source_ns=publication['source_ns'],
                    digest=publication['digest'])
        statuses = [dict(kind='status', source_stamp=10., valid=v) for v in (valid, later)]
        return [statuses[0], pose, statuses[1]], ledger

    def test_causal_order(self):
        for valid, later, expected in ((False, True, 'FAIL'), (True, False, 'PASS')):
            events, ledger = self.causal_fixture(valid, later)
            self.assertEqual(self.causal_result(events, ledger), expected)
            self.assertEqual(self.causal_result([events[1], events[2], events[0]], ledger), expected)

    def test_causal_invalid(self):
        events, ledger = self.causal_fixture()
        events[1]['pose'][0] = float('inf')
        self.assertEqual(self.causal_result(events, None), 'FAIL')
        self.assertEqual(self.causal_result(events, ledger), 'FAIL')
        events[1]['pose'][0] = 0.
        ledger[2]['epoch'] = 1
        self.assertNotEqual(self.causal_result(events, ledger), 'PASS')

        def prepare(output):
            event = dict(events[1], pose=[float('nan'),0,0,0,0,0,1])
            (output/'localization_events.jsonl').write_text(json.dumps(event) + '\n{truncated\n')

        result = self.run_replay('ExportToLocalizationReplay', {'status': 'PASS'}, prepare)
        self.assertEqual(result['status'], 'FAIL')
        self.assertIn('"nan"', json.dumps(result, allow_nan=False))

    def test_causal_unknown(self):
        events, ledger = self.causal_fixture(True, True)
        self.assertEqual(self.causal_result(events, None), 'BLOCKED')
        self.assertEqual(self.causal_result(events, ledger[:-1]), 'BLOCKED')
        missing_context = copy.deepcopy(ledger)
        missing_context[2]['state_seq'] = 2
        self.assertEqual(self.causal_result(events, missing_context), 'BLOCKED')
        self.assertEqual(self.causal_result(events, ledger), 'PASS')
        ledger[2].update(output='prediction', source_ns=11_000_000_000, support_end_ns=11_000_000_000,
                         support_start_ns=10_000_000_000, support_samples=2)
        events[1].update(source_stamp=11., source_ns=11_000_000_000)
        self.assertEqual(self.causal_result(events, ledger), 'PASS')
        incomplete_support = copy.deepcopy(ledger)
        del incomplete_support[2]['support_samples']
        self.assertEqual(self.causal_result(events, incomplete_support), 'BLOCKED')
        ledger[2]['generation'] = 0
        self.assertEqual(self.causal_result(events, ledger), 'FAIL')
        events, ledger = self.causal_fixture(True, True)
        ledger[1]['state_seq'] = ledger[2]['state_seq'] = 7
        ledger[3]['state_seq'] = 8
        self.assertEqual(self.causal_result(events, ledger), 'BLOCKED')
        events, ledger = self.causal_fixture(True, True)
        ledger[3].update(generation=2)
        publication = dict(ledger[2], publication_id=2, stream_seq=2, state_seq=2, generation=2)
        ledger.insert(4, publication)
        ledger[-1]['publications'] = 2
        events.append(dict(events[1]))
        self.assertEqual(self.causal_result(events, ledger), 'BLOCKED')


if __name__ == '__main__':
    unittest.main()
