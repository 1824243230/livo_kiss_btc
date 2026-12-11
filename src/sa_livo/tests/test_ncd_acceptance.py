import unittest
from unittest.mock import patch
import csv
import json
import subprocess
import tempfile
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import ncd_common as common
import ncd_easy as easy
import ncd_medium as medium
import evaluate_ncd as cli

S = 10**9


def pose(x=0, y=0, yaw=0):
    t = np.eye(4)
    t[:3, 3] = [x, y, 0]
    t[:3, :3] = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
    return t


def positions():
    return [pose(*p) for p in [(0, 0), (1, 0), (0, 1), (0, 0), (1, 0), (0, 1)]]


def traj(poses):
    return common.Trajectory(np.arange(len(poses), dtype=np.int64)*100000000, poses)


def counts(labels, edges=(), graph=True, roster=True):
    # A row has one query and one or more first-lap historical targets.
    rows = {q: {j: value for j, value in enumerate(values)}
            for q, values in enumerate(labels, 10)}
    return easy.count_queries(rows, edges, graph_ok=graph, roster_ok=roster,
                              coverage_ok=True)


def progress(t, state='TRACKING', valid=True, epoch=0):
    return dict(ns=int(t*S), epoch=epoch, state=state, valid=valid, attempt=1)


def tracking(epoch_break=False, gap=False, bad=False):
    pg = [progress(100, 'WAIT_STATIONARY', False)]
    samples = []
    for t in np.arange(122, 128, .25):
        ep = int(epoch_break and t >= 124.75)
        pg.append(progress(t, epoch=ep))
        if not gap or not 124 <= t < 125.5:
            samples.append((int(t*S), ep, pose(2 if bad and t==122 else 0)))
    pg.append(progress(136, 'WAIT_STATIONARY', False, pg[-1]['epoch']))
    return medium.score_tracking(pg, samples, lambda ns, t: common.errors(np.eye(4), t))


class NcdAcceptance(unittest.TestCase):
    def test_native_camera_rate_in_mapping_and_localization(self):
        for profile in ('ncd', 'hilti_exp18'):
            for prior in ('', '/tmp/unloaded-map.pcd'):
                with self.subTest(profile=profile, prior=prior):
                    params = cli.effective(['roslaunch', 'sa_livo', profile+'.launch',
                                            'map_path:='+prior])
                    self.assertEqual(params['/laserMapping/common/img_rate_hz'], 0.)

    def test_run_identity_and_camera(self):
        with tempfile.TemporaryDirectory() as td:
            d=Path(td)/'run'
            common.new_dir(d)
            (d/'evidence').write_text('original')
            with self.assertRaises(FileExistsError):
                common.new_dir(d)
            self.assertEqual((d/'evidence').read_text(), 'original')
            self.assertEqual(cli.sensor_profile('cam0')['image'], '/alphasense_driver_ros/cam0/compressed')
            self.assertNotEqual(cli.sensor_profile('cam3')['id'], cli.sensor_profile('cam0')['id'])

    def test_reject_mixed_map(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'map.pcd'
            p.write_bytes(b'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 2 3\n')
            side=Path(str(p)+'.yaml')
            with self.assertRaises((ValueError,OSError)):
                common.map_identity(p,'cam0')
            side.write_text('frame_id: map\nunits: m\nversion: v1\ncalibration_id: cam0\ngravity: [0,0,-9.81]\n')
            expected=common.map_identity(p,'cam0')
            with self.assertRaises(ValueError): common.map_identity(p,'cam3')
            p.write_bytes(p.read_bytes().replace(b'1 2 3',b'2 3 4'))
            with self.assertRaises(ValueError): common.map_identity(p,'cam0',expected)

    def test_medium_offset_survives_alignment(self):
        transform=pose(4,2,70)
        mapped=traj(positions())
        truth=traj([transform@p for p in positions()])
        fit=common.align_easy(mapped,truth,300000000)
        self.assertTrue(fit['usable'])
        np.testing.assert_allclose(fit['transform'],transform,atol=1e-8)
        err=common.world_error(fit,truth,0,pose(2))
        self.assertAlmostEqual(err[0],2)
        self.assertAlmostEqual(err[1],0)

    def test_poor_easy_holdout_blocks_medium_scoring(self):
        mapped=traj(positions())
        truth=traj([p if i<3 else pose(.6)@p for i,p in enumerate(positions())])
        with patch.object(common,'fit_rigid',wraps=common.fit_rigid) as rigid_fit:
            fit=common.align_easy(mapped,truth,300000000)
            rigid_fit.assert_called_once()
        self.assertFalse(fit['usable'])
        self.assertAlmostEqual(fit['holdout_p95'][0],.6)
        self.assertIsNone(common.world_error(fit,truth,0,pose()))

    def test_collinear_holdout_lacks_map_coverage(self):
        poses=positions()[:3]+[pose(x) for x in (1,2,3)]
        fit=common.align_easy(traj(poses),traj(poses),300000000)
        self.assertFalse(fit['usable'])
        self.assertIn('noncollinear',fit['reason'])

    def test_reference_gaps_and_missing_extrinsic(self):
        t=common.Trajectory([1000000000,1100000000,1500000000],[pose(),pose(1,0,90),pose(2)])
        np.testing.assert_allclose(t.at(1050000000),pose(.5,0,45),atol=1e-10)
        self.assertIsNone(t.at(1300000000))
        self.assertIsNone(t.at(1))
        with self.assertRaises(ValueError): common.base_imu(None)

    def test_loop_query_dedup_and_false_edge(self):
        labels=[[True,True]]*4
        edges=[(0,10,True),(1,10,True),(1,11,True)]
        r=counts(labels,edges)
        self.assertEqual((r['H'],r['P'],r['recall'],r['precision'],r['verdict']),(2,4,.5,1,'PASS'))
        self.assertEqual(counts(labels,edges+[(0,12,False)])['verdict'],'FAIL')

    def test_zero_edges_with_and_without_opportunities(self):
        r=counts([[True],[False]])
        self.assertEqual((r['recall'],r['precision'],r['verdict']),(0,None,'FAIL'))
        r=counts([[False]])
        self.assertEqual((r['recall'],r['lower_bound'],r['verdict']),(None,None,'INSUFFICIENT'))

    def test_unknown_opportunities_block_pass(self):
        r=counts([[True]]*4+[[None]]*4,[(0,10,True),(0,11,True),(0,12,True)])
        self.assertEqual((r['Q'],r['H'],r['M'],r['U']),(8,3,1,4))
        self.assertEqual((r['recall'],r['lower_bound'],r['coverage'],r['verdict']),(.75,.375,.5,'INSUFFICIENT'))

    def test_incomplete_query_roster(self):
        r=counts([[True]],[(0,10,True)],roster=False)
        self.assertEqual((r['lower_bound'],r['coverage'],r['verdict']),(None,None,'INSUFFICIENT'))

    def test_truncated_graph_preserves_unresolved_queries(self):
        r=counts([[True],[True]],[(0,10,True)],graph=False)
        self.assertEqual((r['H'],r['M'],r['V'],r['verdict']),(1,0,1,'INSUFFICIENT'))

    def test_unverified_hit_on_known_opportunity(self):
        r=counts([[True],[True,None]],[(0,10,True),(1,11,None)])
        self.assertEqual((r['recall'],r['confirmed_ratio'],r['lower_bound'],r['V']),(None,.5,.5,1))

    def test_loop_trajectories_share_timestamps(self):
        a=traj(positions()); b=common.Trajectory(a.times[1:],a.poses[1:])
        r=easy.compare_tracks(a,b,a)
        self.assertEqual(r['samples'],5)
        self.assertAlmostEqual(r['loop_on']['ate_rmse_m'],0)
        self.assertAlmostEqual(r['loop_off']['endpoint_error'][1],0)

    def test_replay_clock_preflight(self):
        self.assertIsNotNone(medium.clock_issue(False,100,140,5,[(0,'resume',0),(1,'clock',101)],2))
        self.assertIsNotNone(medium.clock_issue(True,100,140,5,[(0,'resume',0)],7))

    def test_paused_and_invalid_replay_clock(self):
        events=[(0,'pause',0),(20,'resume',0),(21,'clock',101),(22,'clock',102)]
        check=lambda e,now:medium.clock_issue(True,100,140,5,e,now)
        self.assertIsNone(check(events,23))
        self.assertIsNotNone(check(events,28))
        self.assertIsNotNone(check(events+[(23,'clock',101)],23))
        self.assertIsNotNone(check(events+[(23,'clock',200)],23))

    def test_measurement_progress_drives_latency(self):
        r=tracking()
        self.assertEqual((r['verdict'],r['first_correct_s']),('PASS',22))
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            self.write_export_fixture(run)
            path=next((run/'medium/a').glob('attempt-*'))
            capture=common.read_json(path/'capture.json')
            common.write_json(path/'capture.json',dict(capture,complete=False,error='timeout: final processed scan'))
            with (path/'events.jsonl').open('a') as out:
                for kind in ('lidar','imu'):
                    out.write(json.dumps(dict(kind=kind,ns=139*S,wall=39.1,clock=139))+'\n')
            m=cli.load_manifest(run)
            cli.score(run,m,cli.input_problems(m),run)
            trial=common.read_json(run/'localization.json')['attempts'][0]
            self.assertEqual(trial['verdict'],'INSUFFICIENT')
            self.assertEqual(trial['progress_diagnostic']['cause'],'unknown')
            self.assertEqual(trial['progress_diagnostic']['lidar_ahead_s'],3)
            self.assertEqual(trial['sensor_inputs']['imu']['last_arrival'],39.1)

    def test_false_tracking_overrides_success(self):
        r=tracking(bad=True)
        self.assertEqual(r['verdict'],'FAIL')
        self.assertEqual(r['false_fixes'][0]['translation_m'],2)

    def test_tracking_window_epoch_and_gap(self):
        self.assertNotEqual(tracking(epoch_break=True)['verdict'],'PASS')
        self.assertEqual(tracking(gap=True)['verdict'],'INSUFFICIENT')
        missing=medium.score_tracking([progress(100),progress(135)],[],lambda *_:(0,0))
        self.assertEqual(missing['verdict'],'INSUFFICIENT')

    def test_clock_retry_preserves_start(self):
        rows=[dict(start='a',verdict='ENV_ERROR'),dict(start='a',verdict='PASS')]
        r=medium.aggregate(['a'],rows)
        self.assertEqual((r['eligible'],r['successes'],len(r['attempts'])),(1,1,2))
        self.assertEqual(medium.aggregate(['a'],rows[:1])['verdict'],'INSUFFICIENT')

    def test_distinct_starts_and_failures(self):
        rows=[dict(start=k,verdict=v) for k,v in [('a','PASS'),('b','PASS'),('c','FAIL'),('c','PASS')]]
        r=medium.aggregate(['a','b','c'],rows)
        self.assertEqual((r['eligible'],r['success_rate'],r['verdict']),(3,2/3,'FAIL'))

    def test_independent_verdicts_and_rescore(self):
        loop=counts([[True]],[(0,10,False)])
        trials=[dict(start=k,verdict='PASS') for k in 'abc']
        self.assertEqual(medium.aggregate(list('abc'),trials)['verdict'],'INSUFFICIENT')
        loc=medium.aggregate(list('abc'),trials+[dict(start='full',plan='full',verdict='PASS')])
        self.assertEqual(cli.verdicts(loop,loc),{'loop':'FAIL','localization':'PASS'})
        # Exercise the public score command, reading recorded exports rather than in-memory labels.
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            self.write_export_fixture(run)
            cmd=[sys.executable,str(cli.ROOT/'scripts/evaluate_ncd.py'),'score','--run',str(run)]
            first=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(first.returncode,1,first.stderr)
            report=common.read_json(run/'summary.json')
            self.assertEqual(report['verdicts'],{'loop':'FAIL','localization':'PASS'})
            self.assertEqual(report['loop']['wrong_edges'],1)
            self.assertEqual(report['localization']['success_rate'],1.)
            self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,1)
            self.assertEqual(common.read_json(run/'summary.json'),report)
            (run/'medium.csv').write_text('unusable Medium truth')
            self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,1)
            self.assertEqual(common.read_json(run/'summary.json')['verdicts'],
                             {'loop':'FAIL','localization':'INSUFFICIENT'})
            self.assertEqual(common.read_json(run/'summary.json')['loop']['wrong_edges'],1)

    def write_export_fixture(self,run):
        # Two Easy laps traverse the same noncollinear route; Medium stays at its origin.
        def loc(i):
            i=i%400
            if i<100:return (i/100,0)
            if i<200:return (1,(i-100)/100)
            if i<300:return (1-(i-200)/100,1)
            return (0,1-(i-300)/100)
        for name in ('easy','medium'):
            with (run/(name+'.csv')).open('w') as f:
                w=csv.writer(f);w.writerow('#sec nsec x y z qx qy qz qw'.split())
                for i in range(801):
                    x,y=loc(i) if name=='easy' else (0,0)
                    w.writerow([100+i//10,(i%10)*100000000,x,y,0,0,0,0,1])
        on=run/'on';off=run/'off'
        (on/'submaps').mkdir(parents=True);off.mkdir()
        pcd='VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n0 0 0\n1 0 0\n0 1 0\n'
        prior=on/'optimized_map.pcd'
        prior.write_text(pcd)
        Path(str(prior)+'.yaml').write_text('units: m\nversion: v1\ncalibration_id: cam0\nframe_id: map\ngravity: [0,0,-9.81]\n')
        identity=common.map_identity(prior,'cam0')
        (on/'submaps.csv').write_text('id,timestamp\n0,100\n1,140\n')
        for i in range(2): (on/'submaps'/('%d.pcd'%i)).write_text(pcd)
        (on/'graph_edges.csv').write_text('a,b,loop,tx,ty,tz,qx,qy,qz,qw\n0,1,1,2,0,0,0,0,0,1\n')
        common.write_json(on/'backend_summary.json',dict(submaps=2,loop_edges=1,finished=True,skipped_frames=0))
        lines=['%.1f %f %f 0 0 0 0 1\n'%(100+i/10,*loc(i)) for i in range(801)]
        for path in (off/'raw_trajectory.tum',on/'optimized_trajectory.tum'):
            path.write_text(''.join(lines))
        common.write_json(off/'run.json',dict(complete=True))
        common.write_json(on/'run.json',dict(complete=True,map=identity))
        sequences={s:dict(bag=str(run/(s+'.bag')),gt=str(run/(s+'.csv'))) for s in ('easy','medium')}
        m=dict(protocol=1,profile={'id':'cam0'},sequences=sequences,starts=[{'id':k} for k in 'abc'],
               split_ns=140*S,files={str(run/(s+'.csv')):common.sha(run/(s+'.csv')) for s in sequences},
               T_base_imu=np.eye(4).tolist(),thresholds={},rig_error=None)
        common.write_json(run/'manifest.json',m)
        digest=common.sha(run/'manifest.json')
        common.write_json(run/'manifest.sha256.json',digest)
        for j,k in enumerate(['a','b','c','full']):
            path=run/'medium'/k/('attempt-%d'%j);path.mkdir(parents=True)
            common.write_json(path/'request.json',dict(start=k,plan=k,created_ns=j,map=identity,manifest_sha256=digest))
            common.write_json(path/'params.json',{'/use_sim_time':True})
            common.write_json(path/'capture.json',dict(complete=True,sim_time=True,begin=100,end=140,
                                                      wait_s=5,last_progress=136))
            events=[dict(kind='resume',wall=0),dict(kind='status',wall=.1,ns=100*S,state='TRACKING',
                                                    valid=True,attempt=19,match_attempts=2,map_version='v1',reason='ok')]
            for i in range(145):
                t=100+i/4
                events.append(dict(kind='clock',wall=i/4+.1,value=t))
                events.append(dict(progress(t),kind='progress',wall=i/4+.11,attempt=19))
                events.append(dict(kind='pose',ns=int(t*S),frame='map',xyz=[0,0,0],
                                   quat=[0,0,0,1],wall=i/4+.12))
            events.append(dict(kind='end',wall=36.2))
            (path/'events.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in events))

    def test_malformed_edge_keeps_later_false_constraint(self):
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp);self.write_export_fixture(run)
            on=run/'on'
            path=on/'graph_edges.csv'
            path.write_text(path.read_text().replace('0,1,1','bad,endpoint,1,0,0,0,0,0,0,1\n0,1,1'))
            ref=common.read_gt(run/'easy.csv',np.eye(4))
            labels=easy.freeze_labels(on,ref,140*S)
            result=easy.score_graph(on,labels,True)
            self.assertEqual((result['verdict'],result['wrong_edges'],result['graph_complete']),('FAIL',1,False))

    def test_missing_off_track_preserves_proven_zero_recall(self):
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            self.write_export_fixture(run)
            (run/'off/raw_trajectory.tum').unlink()
            on=run/'on'
            (on/'graph_edges.csv').write_text('a,b,loop,tx,ty,tz,qx,qy,qz,qw\n')
            summary=common.read_json(on/'backend_summary.json')
            common.write_json(on/'backend_summary.json',dict(summary,loop_edges=0))
            m=cli.load_manifest(run)
            cli.score(run,m,cli.input_problems(m),run)
            loop=common.read_json(run/'loop.json')
            self.assertEqual((loop['verdict'],loop['H'],loop['P']),('FAIL',0,1))
            self.assertIn('reason',loop['trajectories'])
            self.assertEqual(loop['time_coverage']['off']['missing_ns'],[100*S,180*S])
            trial=common.read_json(run/'localization.json')['attempts'][0]
            self.assertEqual(trial['match_attempts'],2)

    def test_torn_capture_preserves_false_fix(self):
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            self.write_export_fixture(run)
            path=next((run/'medium/a').glob('attempt-*/events.jsonl'))
            rows=path.read_text().splitlines()
            i=next(i for i,r in enumerate(rows) if json.loads(r)['kind']=='pose')
            rows[i]=json.dumps(dict(json.loads(rows[i]),xyz=[2,0,0]))
            path.write_text('\n'.join(rows)+'\n{')
            m=cli.load_manifest(run)
            cli.score(run,m,cli.input_problems(m),run)
            result=common.read_json(run/'localization.json')
            self.assertEqual(result['verdict'],'FAIL')
            self.assertAlmostEqual(result['false_fixes'][0]['event']['translation_m'],2)

    def test_missing_anchor_timestamp_preserves_independent_edge(self):
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            self.write_export_fixture(run)
            with (run/'on/submaps.csv').open('a') as f:
                f.write('2,\n')
            m=cli.load_manifest(run)
            cli.score(run,m,cli.input_problems(m),run)
            result=common.read_json(run/'loop.json')
            self.assertEqual((result['verdict'],result['wrong_edges']),('FAIL',1))
            self.assertFalse(result['roster_complete'])
            self.assertIsNone(result['lower_bound'])
            self.assertEqual(common.read_json(run/'localization.json')['verdict'],'PASS')
