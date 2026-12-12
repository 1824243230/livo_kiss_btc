"""ROS-free regression checks for Hawkins global and local localization scores."""
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from score_runs import Outbound, c, score_poses, summarize, tracking_windows


BASELINE = Path(__file__).resolve().parents[1] / 'hawkins_corridor'


class Regression(unittest.TestCase):
    @unittest.skipUnless((BASELINE / 'results.json').is_file(), 'old replay evidence unavailable')
    def test_original_scores_preserved(self):
        previous = c.read_json(BASELINE / 'results.json')
        current = json.loads(json.dumps(summarize(BASELINE), allow_nan=False))
        for key in ('off', 'outbound_map_fit', 'prior_identity', 'loop', 'missing'):
            self.assertEqual(current[key], previous[key])
        for name, trial in previous['localization'].items():
            actual = current['localization'][name]['metrics']
            self.assertEqual({k: actual[k] for k in trial['metrics']}, trial['metrics'])


def pose(x, y, yaw=0.):
    return c.pose([x, y, 0.], Rotation.from_euler('z', yaw, degrees=True).as_quat())


class Scores(unittest.TestCase):
    def test_wait_for_each_mapper_transport(self):
        from ncd_replay import sensor_connections_ready
        profile=dict(lidar='/lidar',imu='/imu',image='/camera')
        rows=[[i,'/ncd_player','i','TCPROS',topic,True] for i,topic in enumerate(profile.values())]
        self.assertTrue(sensor_connections_ready(rows,profile))
        self.assertFalse(sensor_connections_ready(rows[1:],profile))
        rows[1][5]=False
        self.assertFalse(sensor_connections_ready(rows,profile))
        rows[1][5]=True
        rows[1][2]='o'
        self.assertFalse(sensor_connections_ready(rows,profile))

    def test_paired_map_comparison(self):
        from score_runs import compare_maps
        def result(d, a, n=10):
            return dict(times=list(range(n)), fit=dict(
                translation_m=dict(rmse=d,p95=2*d), rotation_deg=dict(p95=a)))
        data=dict(A=result(1,2),Btheta=result(.9,2),B=result(.7,2),C=result(.3,1))
        self.assertTrue(compare_maps(data, range(10))['A->C']['improved'])
        self.assertAlmostEqual(compare_maps(data, range(10))['B->C']['gain']['rmse_m'],.4)
        data['C']=result(.2,1,9)
        self.assertFalse(compare_maps(data, range(10))['A->C']['improved'])
        data['C']=result(.2,2.1)
        self.assertFalse(compare_maps(data, range(10))['B->C']['improved'])
        data['C']=result(.35,1)
        data['C']['fit']['translation_m']['p95']=2
        self.assertFalse(compare_maps(data, range(10))['A->C']['improved'])
        del data['B']
        with self.assertRaises(ValueError):
            compare_maps(data,range(10))

    def test_global_verdict_and_tail(self):
        from score_runs import tail_report, incomplete
        self.progress[4].update(valid=False,state='DEGRADED')
        self.progress[-1].update(valid=False,state='DEGRADED')
        tail=tail_report(self.progress)
        self.assertAlmostEqual(tail['valid_fraction'],.9)
        self.assertAlmostEqual(tail['longest_gap_s'],.5)
        self.assertEqual(tail['last_state'],'DEGRADED')
        self.assertEqual(tail['first_recovery_s'],2.5)
        absolute, local=self.run_scores()
        incomplete(absolute,'no clock')
        self.assertEqual(absolute['verdict'],'FAIL')
        self.assertEqual(absolute['first_correct_s'],None)
        self.assertEqual(local['first_correct_s'],0)
        self.assertLess(tail_report(self.progress[::3]+self.progress[-1:])['valid_fraction'],.5)

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / 'prior.tum'
        # A locally rotated, translated end of an otherwise accurate map.
        self.distortion = pose(2, 0, 50)
        outbound = [pose(0, 0), pose(10, 0), pose(0, 10), pose(10, 10)]
        with self.path.open('w') as f:
            for t, p in enumerate([self.distortion, *outbound[1:]], 1):
                print(t, *p[:3, 3], *Rotation.from_matrix(p[:3, :3]).as_quat(), file=f)
        self.query = pose(.3, .4, 171)
        stamps = list(range(10*c.NS, 16*c.NS, c.NS//2))
        self.truth = c.Trajectory([i*c.NS for i in range(1, 5)] + stamps,
                                  outbound + [self.query]*len(stamps))
        self.truth.split = 5*c.NS
        self.prior = Outbound(self.path, self.truth)
        self.progress = [dict(ns=t, epoch=0, valid=True, state='TRACKING') for t in stamps]
        self.samples = [(t, 0, self.distortion @ self.query) for t in stamps]

    def test_tracking_needs_poses_and_unbroken_validity(self):
        self.assertEqual(tracking_windows(self.progress, []), [])
        self.progress[4].update(valid=False,state='DEGRADED')
        poses = [s for i,s in enumerate(self.samples) if i not in (4,8)]
        spans = tracking_windows(self.progress, poses)
        self.assertEqual([seg['duration_s'] for seg in spans], [1.5, 1., 1.])
        self.assertEqual([seg['start_s'] for seg in spans], [0., 2.5, 4.5])

    def run_scores(self):
        return score_poses(self.progress, self.samples, self.truth, self.prior)

    def test_local_success_keeps_global_failure(self):
        absolute, local = self.run_scores()
        self.assertEqual(absolute['verdict'], 'FAIL')
        self.assertGreater(absolute['translation_m']['max'], .5)
        self.assertEqual(local['verdict'], 'PASS')
        self.assertLess(local['translation_m']['max'], 1e-9)
        self.assertLess(local['rotation_deg']['max'], 1e-9)
        self.assertAlmostEqual(local['anchor_distance_m']['mean'], .5)
        self.assertEqual(local['first_pose']['anchor_ns'], c.NS)
        self.assertEqual(local['within_tolerance_samples'], len(self.samples))

    def test_wrong_output_cannot_select_another_anchor(self):
        self.samples[0] = (self.samples[0][0], 0, self.query)
        _, local = self.run_scores()
        self.assertEqual(local['verdict'], 'FAIL')
        self.assertEqual(local['first_pose']['anchor_ns'], c.NS)
        self.assertAlmostEqual(local['first_pose']['rotation_deg'], 50)
        self.assertEqual(len(local['false_fixes']), 1)

    def test_missing_tracking_evidence(self):
        self.samples.clear()
        for score in self.run_scores():
            self.assertEqual(score['verdict'], 'INSUFFICIENT')
            self.assertIsNone(score['translation_m'])

    def test_gap_over_half_second_breaks_stability(self):
        del self.samples[6]
        _, local = self.run_scores()
        self.assertNotEqual(local['verdict'], 'PASS')
        self.assertLess(local['stable_s'], 5.)

    def test_no_return_frames_in_prior(self):
        self.truth.split = 4*c.NS
        with self.assertRaisesRegex(ValueError, 'return data'):
            Outbound(self.path, self.truth)

    def test_tie_uses_earlier_reference(self):
        self.assertEqual(self.prior.nearest(pose(5, 0)), (0, 5.))


class FrozenProtocol(unittest.TestCase):
    def test_full_loop_isolation(self):
        from run_comparison import paired_prior
        from score_loop import source_counts
        row=dict(source='15',target='1',accepted='1',btc='1',geometry3d='1',
                 btc_tracking='0',nearest='0')
        rows=[row,row,dict(row,target='3',btc='0'),dict(row,source='16',accepted='0'),
              dict(row,target='-1')]
        counts=source_counts(rows,{(1,15):dict(correct=True),(3,15):dict(correct=True)})
        self.assertEqual(counts['btc'],dict(proposed=2,final=1,correct=1,correct_queries=1))
        self.assertEqual(counts['geometry3d'],dict(proposed=3,final=2,correct=2,correct_queries=1))
        self.assertEqual(counts['nearest']['correct_queries'],0)
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp)/'p0'
            pcd=base/'C/mapping/optimized_map.pcd'
            ident={'version':'v1','pcd':'a','metadata':'b'}
            self.assertEqual(paired_prior(base,pcd,ident,ident),pcd)
            for other in ('full','L/off','L/extended','A'):
                with self.assertRaises(ValueError):
                    paired_prior(base,base/other/'mapping/optimized_map.pcd',ident,ident)
            for key in ident:
                with self.assertRaises(ValueError):
                    paired_prior(base,pcd,dict(ident,**{key:'swap'}),ident)

    def test_unconfirmed_loop_cannot_meet_target(self):
        from score_loop import easy
        from run_comparison import loop_target_met
        rows={10:{0:True,1:True}}
        correct=[(0,10,True)]
        for edges,covered,expected in ((correct,True,True),(correct,False,False),
                                       (correct+[(1,10,None)],True,False),
                                       (correct+[(1,10,False)],True,False)):
            scores=easy.count_queries(rows,edges,True,True,covered)
            self.assertEqual(scores['recall'],1.)
            self.assertEqual(loop_target_met(scores),expected)

    def test_loop_support_must_cover_exact_graph(self):
        from run_comparison import check_loop_support
        edge=dict(a=2,b=4)
        row=dict(target=2,source=4,scan_count=2,support_blocks=4,cap=5,
                 raw_trace=7,weighted_trace=3)
        check_loop_support([row],[edge])
        check_loop_support([],[])
        for invalid in ([],[row,row],[dict(row,target=1)],[dict(row,scan_count=0)],
                        [dict(row,support_blocks=0)],[dict(row,weighted_trace='nan')]):
            with self.assertRaises(ValueError):
                check_loop_support(invalid,[edge])

    def test_limited_evidence_replay(self):
        from run_comparison import seal, check_seal
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            evidence=run/'events.jsonl'
            evidence.write_text('pose')
            (run/'results.json').write_text('{"performance_met":false}')
            seal(run)
            check_seal(run)
            evidence.write_text('wrong')
            with self.assertRaises(ValueError):
                check_seal(run)
            evidence.unlink()
            with self.assertRaises(ValueError):
                check_seal(run)

    def test_freeze_and_isolate_outbound(self):
        from run_comparison import lock_inputs, check_window, new_run, mapping_manifest
        import hashlib
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            outbound = root/'input/outbound.bag'
            outbound.parent.mkdir()
            outbound.write_bytes(b'outbound')
            expected = {'input/outbound.bag': hashlib.sha256(b'outbound').hexdigest()}
            locked = lock_inputs(root, expected)
            self.assertEqual(set(locked), set(expected))
            good = new_run(root/'run')
            with self.assertRaises(FileExistsError):
                new_run(good)
            outbound.write_bytes(b'return')
            with self.assertRaises(ValueError):
                lock_inputs(root, expected)
            for forbidden in ['input/return.bag','input/livo.bag','ground_truth_path.csv','full/optimized_map.pcd']:
                with self.assertRaises(ValueError):
                    mapping_manifest({forbidden: locked['input/outbound.bag']})
            check_window(100, 101, 0, 102)
            with self.assertRaises(ValueError):
                check_window(100, 102, 0, 102)
            self.assertFalse((good/'results.json').exists())

    def test_one_recording_four_trials(self):
        from run_comparison import check_slices, TRIALS, TURN
        folder = Path(__file__).resolve().parent
        plans = json.loads((folder/'plans.json').read_text())
        self.assertEqual(tuple(TRIALS), ('static_0','motion_155','motion_205','motion_239'))
        self.assertEqual(TURN,1517157350904154062)
        self.assertEqual([plans[k][0] for k in TRIALS], [189.80595,155,205,239])
        self.assertEqual(check_slices(folder, plans),4)
        plans['motion_155'][0] = 156
        with self.assertRaises(ValueError):
            check_slices(folder, plans)

class DegeneratePlanTests(unittest.TestCase):
    def test_degenerate_input_boundary(self):
        import degenerate_contract as dc
        source = dc.old.read(dc.BASE/'C/manifest.json')
        self.assertEqual(dc.check_source(source, verify_contents=False), source)
        self.assertEqual(len(dc.locks(dc.LOCK)), 29)
        invalid = [dict(source, stop_ns=source['stop_ns']+1), dict(source, reference='truth'),
                   dict(source, bag=str(dc.HERE/'input/return.bag')),
                   dict(source, bag=str(dc.HERE/'input')+'/../input/outbound.bag'),
                   dict(source, trajectory=str(dc.BASE/'A/mapping/raw_trajectory.tum'))]
        for changed in invalid:
            with self.assertRaises(ValueError):
                dc.check_source(changed, verify_contents=False)
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp)/'run'
            dc.fresh(out)
            with self.assertRaises((ValueError, FileExistsError)):
                dc.fresh(out)
            alias = out.parent/'link'
            alias.symlink_to(out)
            with self.assertRaises(ValueError):
                dc.fresh(alias/'new')
            self.assertFalse((out/'new').exists())
        self.assertEqual(dc.old.read(dc.BASE/'C/manifest.json'), source)

    def test_degenerate_plan(self):
        import degenerate_contract as dc
        plan = dc.plan()
        dc.validate_plan(plan)
        self.assertEqual(len(plan['variants']), 8)
        self.assertEqual(len(plan['trials']), 36)
        self.assertEqual(len({tuple(row) for row in plan['trials']}),36)
        for key, bad in [('trials',plan['trials'][1:]), ('threads',{}), ('parallel',4),
                         ('new_map','B'), ('split_ns',dc.old.TURN+1), ('starts',{})]:
            with self.assertRaises(ValueError):
                dc.validate_plan(dict(plan, **{key:bad}))
        plan['modes']['L1']['full_scan_quality_en'] = False
        with self.assertRaises(ValueError):
            dc.validate_plan(plan)
        self.assertEqual(dc.old.localization_config(dc.POST/'D')['localization']['multi_hypothesis_en'], True)

    def test_nested_protocol_mutation(self):
        import degenerate_contract as dc
        import run_degenerate as runner
        from unittest.mock import patch

        for key, sub, value in [('starts','motion_239',[130]),('threads','OMP_NUM_THREADS','99')]:
            changed = dc.plan()
            changed[key][sub] = value
            with self.assertRaises(ValueError):
                dc.validate_plan(changed)
        with self.assertRaises(ValueError):
            dc.validate_plan(dict(dc.plan(), parallel=True))

        # Moving either registered lock must not change the release manifest.
        # Keep the actual two lock digests, without requiring compiled ROS tools.
        def legacy_version():
            return {str(dc.old.LOCK.relative_to(runner.ROOT)):runner.digest(dc.old.LOCK)}

        with tempfile.TemporaryDirectory(dir=runner.ROOT) as tmp, \
                patch.object(dc.old, 'version', legacy_version), \
                patch.object(dc, 'baseline', dc.locks), patch.dict(runner.os.environ, dc.old.THREADS):
            root = Path(tmp)
            run = root/'run'
            run.mkdir()
            runner.save(run/'plan.json', dc.plan())
            registered = runner.runtime()
            runner.save(run/'runtime.json', registered)
            for module in (dc.old, dc):
                lock = module.LOCK
                key = str(Path('openspec/changes')/module.CHANGE/lock.name)
                self.assertEqual(registered['sha256'][key], runner.digest(lock))
                archived = root/'openspec/changes/archive'/('2026-12-12-'+module.CHANGE)/lock.name
                archived.parent.mkdir(parents=True)
                archived.write_bytes(lock.read_bytes())
                with patch.object(module, 'LOCK', archived):
                    self.assertEqual(runner.validated(run), run)
                    archived.write_bytes(b'changed')
                    with self.assertRaisesRegex(ValueError, 'machine or binary drift'):
                        runner.validated(run)
            registered['sha256']['validation/hawkins_v2/run_degenerate.py'] = '0'*64
            (run/'runtime.json').write_text(json.dumps(registered))
            with self.assertRaisesRegex(ValueError, 'machine or binary drift'):
                runner.validated(run)

    def test_sealed_parent_cannot_be_output(self):
        import degenerate_contract as dc
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            for name in ('seal.json','plan.json'):
                (root/name).write_text('{}')
                with self.assertRaises(ValueError):
                    dc.fresh(root/'new')
                self.assertFalse((root/'new').exists())
                (root/name).unlink()


class DegenerateScores(unittest.TestCase):
    def test_guarded_mapping_comparison(self):
        from copy import deepcopy
        from score_degenerate import guarded_comparison, score_mapping, stats

        # A synthetic traverse drifts 6 m backwards, 3 m sideways and 4 degrees
        # over the first section. The last section has a zero reference chord.
        seconds = np.arange(127)
        times = ((seconds + 1) * c.NS).tolist()
        poses = [pose(min(t, 95), max(0, min(30, t-65))) for t in seconds]
        truth = c.Trajectory(times, poses)
        truth.split = times[-1] + 1
        gyro_ns = np.arange(times[0], times[-1]+1, c.NS//100)
        gyro = (gyro_ns, np.tile([0., 0., .01], (len(gyro_ns), 1)))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            raw = root/'raw_trajectory.tum'
            with raw.open('w') as stream:
                for t, p in zip(seconds, poses):
                    yaw = 4. if t == 65 else 0.
                    q = Rotation.from_euler('z', yaw, degrees=True).as_quat()
                    print(t+1, p[0,3]-.1*t, p[1,3]+.05*t, 0., *q, file=stream)
            (root/'observations.csv').write_text('stamp_ns,bgx,bgy,bgz,bax,bay,baz\n' +
                ''.join(f'{ns},0,0,.005,0,.08,0\n' for ns in times))
            baseline = score_mapping(raw, truth, times, gyro)
        section = baseline['sections_s']['5-65']
        self.assertAlmostEqual(section['along_m'], -6.)
        self.assertAlmostEqual(section['orthogonal_m'], 3.)
        self.assertAlmostEqual(section['yaw_error_deg'], 4.)
        self.assertAlmostEqual(section['gyro_yaw_error_deg'], np.degrees(60*.005))
        self.assertAlmostEqual(section['bg_rad_s']['mean'][2], .005)
        self.assertAlmostEqual(section['ba_m_s2']['mean'][1], .08)
        self.assertIsNone(baseline['sections_s']['95-125']['along_m'])
        self.assertEqual(baseline['rpe_s']['30']['rotation_deg']['n'], len(times)-30)

        baseline['fit'].update(translation_m=dict(rmse=2., p95=3.),
                               rotation_deg=dict(p95=2.), endpoint_relative_error_m_deg=[8., 3.])
        baseline['rpe_s']['30'] = {k: stats([2.]*100) for k in ('translation_m','rotation_deg')}
        better = deepcopy(baseline)
        better['fit']['translation_m'].update(rmse=.2, p95=.3)
        better['rpe_s']['5']['translation_m'] = stats([0.]*100)
        def compare(sample):
            return guarded_comparison(baseline, sample, times)
        self.assertTrue(compare(better)['improved'])
        self.assertTrue(compare(better)['research_target'])
        self.assertTrue(compare(better)['stage_target'])
        for field in ('translation_m', 'rotation_deg'):
            candidate = deepcopy(better)
            candidate['rpe_s']['30'][field] = stats([1.]*99+[30.])
            self.assertFalse(compare(candidate)['improved'], field)
            candidate['rpe_s']['30'][field] = stats([1.]*90+[3.]*10)
            self.assertTrue(compare(candidate)['improved'], field)
        for key in ('rmse','p95'):
            candidate = deepcopy(better)
            candidate['fit']['translation_m'][key] = baseline['fit']['translation_m'][key]
            self.assertFalse(compare(candidate)['improved'])
        for endpoint in ([8.0001, 3.], [8., 3.0001]):
            candidate = deepcopy(better)
            candidate['fit']['endpoint_relative_error_m_deg'] = endpoint
            self.assertFalse(compare(candidate)['improved'])
        candidate = deepcopy(better)
        candidate['fit']['rotation_deg']['p95'] = 2.00001
        self.assertFalse(compare(candidate)['improved'])
        candidate = deepcopy(better)
        candidate['fit']['translation_m'].update(rmse=1., p95=1.2)
        self.assertFalse(compare(candidate)['stage_target'])
        for invalid in (dict(better, times=times[:-1]), dict(better, raw_sha256='changed')):
            self.assertFalse(compare(invalid)['complete'])
            self.assertFalse(compare(invalid)['improved'])

    def test_failed_solver_evidence(self):
        from run_degenerate import solver_failure, MANIFEST
        with tempfile.TemporaryDirectory() as tmp:
            group=Path(tmp)
            (group/'solve.log').write_text('usage: offline_mapping invalid arguments')
            with self.assertRaises(ValueError):
                solver_failure(group,'C1')
            (group/'solve.log').write_text('frames=1275 imu=26328 scans=1307 points=16796433\noffline_mapping failed: solver diverged\n')
            (group/'mapping.failure.test').write_text(json.dumps(dict(
                complete=False, manifest=str(MANIFEST), error='solver diverged')))
            self.assertIn('diverged',solver_failure(group,'C1'))
            # FullReport is multiline and ends with a newline. A substring
            # must never stand in for the complete reason in the solve log.
            message = 'rejected solve: \nSolver Summary\n\n   Cost  3.1\nTermination: NO_CONVERGENCE\n'
            (group/'solve.log').write_text(
                'frames=1275 imu=26328 scans=1307 points=16796433\noffline_mapping failed: '+message+'\n')
            for reason in (message,'NO_CONVERGENCE',message.replace('3.1','3.2'),'',True):
                (group/'mapping.failure.test').write_text(json.dumps(dict(
                    complete=False,manifest=str(MANIFEST),error=reason)))
                if reason==message:
                    self.assertEqual(solver_failure(group,'C3n'),message)
                else:
                    with self.assertRaises(ValueError):
                        solver_failure(group,'C3n')

    def test_mismatched_holdout(self):
        from run_degenerate import holdout_summary, digest, RIG, dc
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder/'holdout.csv').write_text('records')
            source = folder/'mapping'
            source.mkdir()
            (source/'offline_summary.yaml').write_text('frozen')
            spec = dict(sha256={'camera':'A'})
            d = dict(complete=True, schema='offline-degenerate-v1',source_summary_sha256=digest(source/'offline_summary.yaml'),
                     variant='C0',stop_ns=dc.old.TURN,input_sha256=spec['sha256'],
                     sha256={'holdout.csv':digest(folder/'holdout.csv')})
            for key,bad in [('variant','C5'),('complete',False),('source_summary_sha256','x'),('input_sha256',{}),('stop_ns',0)]:
                for data in (d,dict(d,**{key:bad})):
                    path = folder/'offline_summary.yaml'
                    path.write_text(json.dumps(data))
                    (folder/'offline_summary.sha256').write_text(digest(path))
                    if data==d:
                        self.assertEqual(holdout_summary(folder,'C0',spec,source),d)
                    else:
                        with self.assertRaises(ValueError):
                            holdout_summary(folder,'C0',spec,source)

    def test_locator_matrix(self):
        import degenerate_contract as dc
        assets = dict(prior='/C/map.pcd',index='/C/outbound.idx',evidence='/C/outbound.rays',
                      sha256={'evidence':'c'*64})
        rows = dc.assignments(True)
        self.assertEqual([sum(r['map']==label for r in rows) for label in ('C','C5')],[28,8])
        missing = dc.assignments(False)
        self.assertEqual([r['map'] for r in missing if r['unavailable']],['C5']*8)
        self.assertEqual(sum(dc.plan()['modes']['L1'].values()),1)
        self.assertTrue(dc.plan()['modes']['L1']['full_scan_quality_en'])
        prefix = dc.PREFIX
        for row in rows:
            name,mode = row['name'],row['mode']
            actual = dc.old.read(dc.POST/'D/localization'/name/'params.json')
            options = dc.profile(mode,assets)['localization']
            actual.update({prefix+k:v for k,v in options.items()})
            actual[prefix+'map_path'] = assets['prior']
            actual[prefix+'metadata_path'] = assets['prior']+'.yaml'
            trial = actual['/laserMapping/evaluation/output_dir']
            dc.validate_parameters(actual,dict(actual),mode,name,assets,trial)
            for key,value in [('map_index_path','wrong'),('motion_query',not dc.old.TRIALS[name][2]),
                              ('evidence_path','wrong'),('full_scan_quality_en',not options['full_scan_quality_en'])]:
                wrong = {**actual,prefix+key:value}
                with self.assertRaises(ValueError):
                    dc.validate_parameters(wrong,wrong,mode,name,assets,trial)
            with self.assertRaises(ValueError):
                dc.validate_parameters(actual,{**actual,prefix+'max_attempts':99},mode,name,assets,trial)

    def _trial(self, path):
        from types import SimpleNamespace
        origin = 1517157219794140100
        begin = origin + 239*c.NS
        times = list(range(begin, begin+40*c.NS, c.NS//2))
        truth = c.Trajectory([origin]+times, [np.eye(4)]*(len(times)+1))
        truth.split = origin + 131*c.NS
        prior = SimpleNamespace(stamps=[origin], transform=np.eye(4), poses=[np.eye(4)],
                                reference=[np.eye(4)], nearest=lambda gt: (0, 0.))
        identity = dict(version='frozen')
        profile = dict(lidar='/lidar', imu='/imu', image='/image')
        c.write_json(path/'manifest.json', dict(profile=profile))
        c.write_json(path/'params.json', {'/laserMapping/localization/motion_query':True,
            '/laserMapping/localization/enabled':True, '/laserMapping/loop_closure/enabled':False})
        c.write_json(path/'request.json', dict(start_s=239, motion_query=True, map=identity,
                     input_counts={topic:len(times) for topic in profile.values()}))
        c.write_json(path/'capture.json', dict(complete=True, sim_time=True, begin=begin/c.NS,
                     end=times[-1]/c.NS, last_progress=times[-1]/c.NS, wait_s=3))
        (path/'launch.log').write_text('map preparation: 0.12 s\n')
        (path/'queries').mkdir()
        (path/'queries/1.pcd').write_bytes(b'query')
        c.write_json(path/'queries/1.yaml', dict(launch_stamp=begin/c.NS, anchor_stamp=begin/c.NS))
        events = [dict(kind='resume', wall=0.)]
        for tick, stamp in enumerate(times):
            wall = tick/2
            events.append(dict(kind='clock', wall=wall, value=stamp/c.NS))
            events.extend(dict(kind=k, wall=wall, ns=stamp) for k in profile)
            state = 'TRACKING' if tick >= 60 else 'VERIFYING' if tick else 'RELOCALIZING'
            row = dict(state=state, wall=wall, valid=tick >= 60, ns=stamp, attempt=1)
            events.append(dict(row, kind='progress', epoch=0))
            events.append(dict(row, kind='status', reason='test', map_version='frozen'))
            if tick >= 60:
                events.append(dict(kind='pose', wall=wall, ns=stamp, frame='map', xyz=[.5,0.,0.],
                                   quat=Rotation.from_euler('z', 5., degrees=True).as_quat().tolist()))
        events.append(dict(kind='end', wall=40.))
        return (path, truth, prior, identity), events

    def test_strict_global_and_tail(self):
        from score_degenerate import score_trial
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            args, events = self._trial(path)
            def run(rows, **options):
                (path/'events.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in rows))
                return score_trial(*args, **options)
            def without_tracking(where, state):
                for e in events:
                    if where(e['wall']):
                        if e['kind'] == 'pose':
                            continue
                        if e['kind'] in ('progress', 'status'):
                            e = dict(e, state=state, valid=False)
                    yield e
            exact = run(events)
            self.assertEqual(exact['metrics']['verdict'], 'PASS')
            self.assertEqual(exact['metrics']['stable_start_s'], 30.)
            self.assertEqual(exact['longest_correct_s'], 9.5)
            self.assertEqual(exact['unpublished_s'], 30.)
            self.assertEqual(exact['fixed_tail']['end_ns'], 1517157498794140100)
            self.assertTrue(exact['fixed_tail']['passed'])
            self.assertFalse(run(events, input_overflow=1)['fixed_tail']['passed'])
            self.assertEqual(run(without_tracking(lambda t: t == 30, 'VERIFYING'))['metrics']['verdict'], 'FAIL')
            for limit, expected in ((35, 'PASS'), (34.5, 'FAIL')):
                short = run(without_tracking(lambda t: t > limit, 'DEGRADED'))
                self.assertEqual(short['metrics']['verdict'], expected)
            for shift, expected in ((150_000_000, True), (150_000_001, False)):
                skewed = run(dict(e, ns=e['ns']+shift) if e['kind']=='lidar' and e['wall']==39.5
                             else e for e in events)
                self.assertEqual(skewed['fixed_tail']['passed'], expected)
            never = run(without_tracking(lambda t: t >= 30, 'VERIFYING'))
            self.assertEqual(never['metrics']['verdict'], 'FAIL')
            self.assertTrue(never['fixed_tail']['cold_start_failed'])
            self.assertEqual(never['fixed_tail']['longest_gap_s'], 5.)
            self.assertEqual(never['unpublished_s'], 40.)
            degraded = run(without_tracking(lambda t: t == 36, 'DEGRADED'))
            self.assertEqual(degraded['metrics']['verdict'], 'PASS')
            self.assertEqual(degraded['longest_correct_s'], 5.5)
            self.assertEqual(degraded['fixed_tail']['degradations'], 1)
            self.assertEqual(degraded['fixed_tail']['valid_fraction'], .9)
            self.assertFalse(degraded['fixed_tail']['passed'])
            for fields in (dict(xyz=[.50001,0.,0.]),
                           dict(quat=Rotation.from_euler('z', 5.0001, degrees=True).as_quat().tolist())):
                wrong = run(dict(e, **fields) if e['kind']=='pose' and e['wall']==36 else e for e in events)
                self.assertEqual(wrong['metrics']['verdict'], 'FAIL')
                self.assertEqual(wrong['wrong_count'], 1)
                self.assertEqual(wrong['first_wrong']['seconds'], 36.)
                self.assertEqual(wrong['fixed_tail']['valid_fraction'], .9)
            emitted = ('progress', 'pose', 'status')
            gap = run(e for e in events if e['wall'] != 36 or e['kind'] not in emitted)
            self.assertEqual(gap['fixed_tail']['longest_gap_s'], .5)
            stopped = run(e for e in events if e['wall'] < 39.5 or e['kind'] not in emitted)
            self.assertFalse(stopped['evidence_complete'])
            self.assertEqual(stopped['metrics']['verdict'], 'INSUFFICIENT')
            self.assertEqual(stopped['tail']['valid_fraction'], 1.)
            self.assertEqual(stopped['fixed_tail']['longest_gap_s'], 1.)
            self.assertFalse(stopped['fixed_tail']['last_correct'])
            for kind in ('pose', 'imu', 'status'):
                missing = run(e for e in events if e['wall'] != 39.5 or e['kind'] != kind)
                self.assertFalse(missing['evidence_complete'])
                self.assertFalse(missing['fixed_tail']['passed'])

    def test_tail_epoch_and_left_support(self):
        from score_degenerate import fixed_tail
        end = 40*c.NS
        stamps = range(end-5*c.NS-c.NS//4, end, c.NS//2)
        progress = [dict(ns=t, epoch=1, valid=True, state='TRACKING') for t in stamps]
        correct = {(1, t) for t in stamps}
        self.assertTrue(fixed_tail(progress, correct, end, True, 0)['passed'])
        progress[0]['epoch'] = 0
        self.assertEqual(fixed_tail(progress, correct, end, True, 0)['valid_fraction'], .95)
        progress[0]['epoch'] = 1
        progress[-1]['state'] = 'DEGRADED'
        self.assertFalse(fixed_tail(progress, correct, end, True, 0)['last_correct'])
        self.assertEqual(fixed_tail(progress, correct, end, True, 0)['longest_gap_s'], .25)

    def test_frozen_recomputation(self):
        from run_comparison import seal, check_seal
        from score_degenerate import score_trial
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            args, events = self._trial(path)
            next(e for e in events if e['kind']=='pose')['xyz'][0] = 51.
            log = path/'events.jsonl'
            log.write_text(''.join(json.dumps(e)+'\n' for e in events))
            diagnostic = path/'candidates.json'
            c.write_json(diagnostic, dict(attempt=1, supported=False))
            results = path/'results.json'
            c.write_json(results, score_trial(*args))
            seal(path)
            check_seal(path)
            replay = json.loads(json.dumps(score_trial(*args), allow_nan=False))
            self.assertEqual(replay, c.read_json(results))
            self.assertTrue(replay['evidence_complete'])
            self.assertEqual(replay['metrics']['verdict'], 'FAIL')
            self.assertEqual(replay['wrong_count'], 1)
            for item in (path/'queries/1.yaml', diagnostic, results, log):
                original = item.read_bytes()
                if item.suffix == '.yaml':
                    item.unlink()
                    with self.assertRaisesRegex(ValueError, 'query'):
                        score_trial(*args)
                elif item == log:
                    item.write_text(''.join(json.dumps(e)+'\n' for e in events if e['kind']!='imu'))
                    partial = score_trial(*args)
                    self.assertEqual(partial['metrics']['verdict'], 'FAIL')
                    self.assertFalse(partial['evidence_complete'])
                else:
                    item.write_text('{}')
                with self.assertRaises(ValueError):
                    check_seal(path)
                item.write_bytes(original)
            check_seal(path)



class CandidateScores(unittest.TestCase):
    def setUp(self):
        from types import SimpleNamespace
        from score_degenerate import candidate_summary
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)
        (self.path/'queries').mkdir()
        self.extrinsic = pose(1.5, -2, 90)
        c.write_json(self.path/'params.json', {
            '/laserMapping/extrin_calib/extrinsic_R': self.extrinsic[:3,:3].ravel().tolist(),
            '/laserMapping/extrin_calib/extrinsic_T': self.extrinsic[:3,3].tolist(),
            '/laserMapping/localization/direction_check_en': True})
        self.prior = SimpleNamespace(transform=pose(8, -3, -47))
        def at(stamp):
            self.assertLessEqual(stamp, 154*c.NS, 'post-handoff reference used')
            return pose(stamp/c.NS, 0, 35.)
        truth = SimpleNamespace(at=at)
        self.rows, self.progress = [], []
        def summarize():
            for name, rows in [('verification', self.rows), ('events', self.progress)]:
                (self.path/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
            return candidate_summary(self.path, truth, self.prior)
        self.score = summarize

    def lidar(self, stamp, angle=0.):
        imu = pose(stamp, 0, 35.+angle)
        lidar = np.linalg.inv(self.prior.transform) @ imu @ self.extrinsic
        return [*lidar[:3,3], *Rotation.from_matrix(lidar[:3,:3]).as_quat()]

    def launch(self, attempt):
        self.anchor = t = 100+10*attempt
        meta = dict(anchor_stamp=t, launch_stamp=t+1)
        c.write_json(self.path/'queries'/f'{attempt}.yaml', meta)
        (self.path/'queries'/f'{attempt}.pcd').write_bytes(b'query')
        self.progress.append(dict(kind='progress', attempt=attempt, epoch=0, ns=(t+1)*c.NS,
                                  state='RELOCALIZING'))
        self.base = dict(attempt=attempt, session=4, epoch=0, scan_id=t*c.NS, stamp=t+1,
                         boundary=t+1, anchor_stamp=t, reason='', running=0, pending=0,
                         replaced=0, skipped=0)
        self.rows.append(dict(self.base, event='launch'))

    def search(self, seed_angle=0., retained=True):
        p = self.lidar(self.anchor, seed_angle)
        q = dict(job=0, level=0, pairs=80, opposite=False, seed=p,
                 pose=p if retained else None, accepted=retained, inliers=50, overlap=.9,
                 reason='accepted' if retained else 'rejected')
        self.rows.append(dict(self.base, event='search', complete=True, gravity='available',
            jobs=[dict(tile=0, depth=0, residual='exhausted', levels=['completed'])],
            stages=[dict(job=0, level=0, name='gicp', elapsed=.1)], proposals=[q],
            candidates=[p] if retained else []))

    def compare(self, winner):
        h = dict(pose=self.lidar(self.anchor), support=4, conflict=0, unknown=2,
                 opposite_support=0, opposite_conflict=4, visual='unknown', views=2,
                 scans=2, bands=[])
        self.rows.append(dict(self.base, event='compare', stamp=self.anchor+2, boundary=self.anchor+2,
                              hypotheses=[h], winner=winner,
                              winner_without_far=-1, visual_sources=[-1,-1]))

    def test_candidate_prefix(self):
        self.launch(1)
        self.rows.append(dict(self.base, event='cancel', reason='timeout'))
        self.launch(2)
        self.search(179.)
        self.launch(3)
        self.search(retained=False)
        self.launch(4)
        self.search()
        self.rows.append(dict(self.base, event='queue', running=1, pending=1))
        self.rows.append(dict(self.base, event='replace', running=1, pending=1, replaced=1))
        self.rows.append(dict(self.base, event='skip', replaced=1, skipped=1))
        self.compare(-1)
        self.launch(5)
        self.search()
        self.compare(0)
        self.rows.append(dict(self.base, event='decision', stamp=152, boundary=152, pose=self.lidar(150)))
        for kind, stamp in [('final',153), ('final',154), ('recovery',154)]:
            self.rows.append(dict(self.base, event=kind, stamp=stamp, boundary=stamp,
                                  pose=self.lidar(stamp), reason='accepted'))
        self.launch(6)
        self.search()
        report = self.score()
        self.assertEqual(report['launches'], 6)
        self.assertEqual(report['first_recovery_ns'], 154*c.NS)
        self.assertEqual([r['classification'] for r in report['prefix']],
                         ['cancelled','no_generation','filtered','insufficient','correct_commit'])
        self.assertAlmostEqual(report['prefix'][1]['candidates'][0]['heading_error_deg'], 179.)
        self.assertEqual(report['prefix'][2]['correct_seeds'], 1)
        self.assertEqual(report['prefix'][3]['comparisons'][0]['winner'], -1)
        self.assertEqual(report['prefix'][4]['comparisons'][0]['winner_without_far'], -1)
        self.assertLess(report['prefix'][4]['recovery']['translation_m'], 1e-10)
        for key in ('running_peak','pending_peak','replaced','skipped'):
            self.assertEqual(report['schedule'][key], 1)
        json.dumps(report, allow_nan=False)

    def test_forward_and_reverse_gravity_sources(self):
        self.launch(1)
        self.search()
        proposal=self.rows[-1]['proposals'][0]
        for reverse in (True,False):
            proposal.update(job=-1,opposite=reverse)
            result=self.score()['prefix'][0]
            self.assertEqual(result['correct_sources'][0]['opposite'],reverse)
        for job,level in ((-2,0),(-1,-1),(1,0)):
            proposal.update(job=job,level=level)
            with self.assertRaisesRegex(ValueError,'outside recorded'):
                self.score()

    def test_gravity_and_image_sources(self):
        self.launch(1)
        self.search()
        self.rows[-1]['proposals'][0].update(job=-1, opposite=True)
        self.compare(-1)
        a, b = 111250000000, 111750000000
        self.progress.extend(dict(kind='image', ns=ns) for ns in (a,b,113*c.NS))
        self.rows[-1]['visual_sources'] = [a,b]
        trace = self.score()['prefix'][0]
        self.assertEqual(trace['correct_sources'][0]['job'], -1)
        self.assertEqual(trace['comparisons'][0]['visual_sources'], [a,b])
        for sources in ([a,a], [a,b+1], [a,113*c.NS]):
            self.rows[-1]['visual_sources'] = sources
            with self.assertRaisesRegex(ValueError, 'visual'):
                self.score()
        self.rows[-1]['visual_sources'] = [a,b]
        self.rows.insert(1, dict(self.base, event='cancel'))
        with self.assertRaisesRegex(ValueError, 'cancel'):
            self.score()

    def test_candidate_launch_and_eof(self):
        self.launch(1)
        self.assertEqual(self.score()['counts']['incomplete'], 1)
        self.rows.append(dict(self.base, event='skip', reason='missing scan ID'))
        self.rows.append(dict(self.base, event='cancel', reason='timeout'))
        self.assertEqual(self.score()['counts']['cancelled'], 1)
        self.rows = self.rows[:1]
        self.progress.append(dict(self.progress[0], state='VERIFYING'))
        self.rows.append(dict(self.base, event='cancel'))
        with self.assertRaisesRegex(ValueError, 'search'):
            self.score()
        self.rows.pop()
        with self.assertRaisesRegex(ValueError, 'search'):
            self.score()
        self.search()
        self.compare(-1)
        self.assertEqual(self.score()['counts']['insufficient'], 1)
        for index, changed in [(0,dict(stamp=115)), (1,dict(session=7)), (1,dict(attempt=3)),
                               (1,dict(anchor_stamp=109)), (1,dict(epoch=1)), (2,dict(winner=2))]:
            original = self.rows[index]
            self.rows[index] = dict(original, **changed)
            with self.assertRaises(ValueError):
                self.score()
            self.rows[index] = original
        self.rows.pop(0)
        with self.assertRaisesRegex(ValueError, 'launch'):
            self.score()

    def test_rejected_refinement_and_unobserved_seeds(self):
        self.launch(1)
        self.search(179., retained=False)
        proposal = self.rows[-1]['proposals'][0]
        proposal.update(pose=self.lidar(self.anchor), reason='independent geometric validation failed')
        self.assertEqual(self.score()['counts']['filtered'], 1)
        proposal.update(reason='GICP did not converge')
        self.assertEqual(self.score()['counts']['no_generation'], 1)
        self.rows[-1]['proposals'] = []
        params = c.read_json(self.path/'params.json')
        params['/laserMapping/localization/direction_check_en'] = False
        c.write_json(self.path/'params.json', params)
        self.assertEqual(self.score()['counts']['unknown'], 1)


class EndToEnd(unittest.TestCase):
    def test_degenerate_end_to_end(self):
        import run_degenerate as r
        import degenerate_contract as dc
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp).resolve()
            maps=r.new_run(root/'mapping')
            trials=r.new_run(root/'localization')
            variants={}
            for label in dc.VARIANTS:
                group=r.new_run(maps/label)
                (group/'mapping').mkdir()
                variants[label]=dict(solve_exit=0,available=True)
                r.save(group/'solve.command.json',dict(exit=0))
                r.save(group/'verify.command.json',dict(exit=0))
            r.save(maps/'mapping_inputs.json',dict(audit={'counts':123}))
            r.save(maps/'collection.json',dict(groups=variants))
            r.seal(maps)
            rows=dc.assignments(True)
            for row in rows:
                group=trials/row['map']/row['mode']
                group.mkdir(exist_ok=True,parents=True)
                row['exit']=0
                r.save(group/(row['name']+'.command.json'),dict(exit=0))
            r.save(trials/'collection.json',dict(rows=rows))
            r.seal(trials)
            with patch.object(r,'audit_outbound',return_value={'counts':123}):
                self.assertEqual(len(r.check_collection(root)[1]['rows']),36)
                for target in [trials/'C/L2/motion_205.command.json',maps/'C1/verify.command.json']:
                    original=target.read_bytes()
                    target.write_bytes(original+b' ')
                    with self.assertRaises(ValueError):
                        r.check_collection(root)
                    target.write_bytes(original)
                for field in ('rows','unavailable'):
                    bad = rows[:-1] if field=='rows' else [dict(row,unavailable='missing') for row in rows]
                    (trials/'collection.json').write_text(json.dumps(dict(rows=bad)))
                    (trials/'seal.json').unlink()
                    r.seal(trials)
                    with self.assertRaises(ValueError):
                        r.check_collection(root)
            gate = dict(improved=True,stage_target=True)
            official = dict(passed=4,wrong_count=0,overflows=0,
                            trials={'motion_239':{'fixed_tail':{'passed':True}}})
            def verdict(**changes):
                return r.performance({'C5':gate},{'C5':{'L6':{**official,**changes}}})
            self.assertTrue(verdict())
            self.assertFalse(verdict(wrong_count=1))
            self.assertFalse(verdict(passed=3))
            self.assertFalse(verdict(overflows=1))
            self.assertFalse(verdict(trials={'motion_239':{'fixed_tail':{'passed':False}}}))
            for key in ('improved','stage_target'):
                gate[key]=False
                self.assertFalse(verdict())
                gate[key]=True
            with self.assertRaises(ValueError):
                r.performance({'C5':gate},{'C5':{'L6':dict(official,passed=5)}})

    def test_probe_failure_not_a_performance_failure(self):
        import run_degenerate as r
        groups = {label:{'available':True} for label in r.dc.VARIANTS}
        self.assertEqual(r.mapping_exit(dict(online_exit=1,groups=groups)),2)
        result=dict(online_exit=0,groups=groups,online=dict(identical_stamps=True,timing=dict(dropped_frames=1)))
        self.assertEqual(r.mapping_exit(result),1)
        result['online']['timing']['dropped_frames']=0
        self.assertEqual(r.mapping_exit(result),0)
        result['groups']['C5']['available']=False
        self.assertEqual(r.mapping_exit(result),1)

if __name__ == '__main__':
    unittest.main()
