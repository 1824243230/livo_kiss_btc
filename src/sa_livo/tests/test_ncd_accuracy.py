import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import accuracy_ncd as accuracy
import score_accuracy_ncd as scorer
import motion_ncd_study as motion


class AccuracyTests(unittest.TestCase):
    def test_replay_enforces_cloud_integrity_for_all_sources(self):
        import ncd_btc_study as btc
        from ncd_common import sha,write_json
        config=accuracy.ROOT/'src/btc_descriptor/config/config_indoor.yaml'
        cloud=accuracy.ROOT/'build/sa_livo/localization_fixtures/btc_observable.pcd'
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            (root/'submaps').mkdir()
            nodes=[]
            for i in range(6):
                file=root/('submaps/%d.pcd'%i)
                file.symlink_to(cloud)
                nodes.append(dict(id=i,stamp=1.+40*i,cloud=str(file)))
            table=root/'submaps.csv';status=root/'backend_summary.json'
            def bound(table_text,dropped):
                table.write_text(table_text)
                write_json(status,dict(finished=True,skipped_frames=dropped,submaps=len(nodes)))
                receipt=dict(files={str(f.relative_to(root)):sha(f) for f in (table,status,*sorted((root/'submaps').iterdir()))})
                return btc.bound_nodes(root,receipt,nodes)
            legacy='id\n0\n1\n2\n3\n4\n5\n'
            self.assertEqual([r['cloud_complete'] for r in bound(legacy,0)],[True]*6)
            self.assertEqual([r['cloud_complete'] for r in bound(legacy,1)],[None]*6)
            roster=bound('id,cloud_complete\n0,0\n1,\n2,1\n3,0\n4,\n5,1\n',1)
            for mode in ('btc','refit','nearest','cloud_nearest'):
                plan=dict(config=str(config),similarity=.60,min_btc_score=.5,exclusion_seconds=30.,
                          radius=.3,min_overlap=.35,max_rmse=.15,min_eigen_ratio=.0001,min_triangles=6,
                          nodes=[dict(r) for r in roster])
                del plan['nodes'][4]['cloud_complete']  # A legacy plan with no per-cloud claim.
                if mode=='refit':plan.update(weak_budget=2,refit_consensus=True)
                nearest='nearest' in mode
                if nearest:
                    for n in plan['nodes']:n['raw_xyz']=[.05 if n['id']==2 else 0.,0.,0.]
                if mode=='cloud_nearest':
                    plan['independent_nearest']=True
                    for n in plan['nodes']:n['raw_quat']=[0,0,0,1]
                write_json(root/'plan.json',plan)
                subprocess.run([str(btc.BINARY),str(root/'plan.json'),str(root/mode)]+(['nearest'] if nearest else []),
                               check=True,capture_output=True)
                rows=btc.csv_rows(root/mode/'queries.csv')
                excluded=[rows[i] for i in (0,1,3,4)]
                self.assertEqual([r['reason'] for r in excluded],['realtime_overflow','unknown_cloud_integrity']*2)
                self.assertTrue(all(int(r['descriptors'])==0 for r in excluded))
                self.assertGreater(int(rows[2]['descriptors']),0)
                pairs={(int(r['id']),int(r['target'])) for r in btc.csv_rows(root/mode/'ranked.csv')}
                self.assertEqual(pairs,{(5,2)})

    def test_height_controls_keep_missing_evidence(self):
        from ncd_height_study import motion_strata
        times=np.arange(8,dtype=np.int64)*10**9
        poses=np.repeat(np.eye(4)[None,:,:],len(times),axis=0)
        poses[:,0,3]=np.arange(len(times))
        measured=poses.copy();measured[:,2,3]=.14
        result=motion_strata(times,poses,measured)
        self.assertEqual(result['level']['samples'],7)
        self.assertAlmostEqual(result['level']['abs_z_p95'],.14)
        self.assertIsNone(result['turn']['abs_z_p95'])
        self.assertEqual(result['turn']['samples'],0)

    def test_loop_factorial_and_fixed_edge_ablation(self):
        import ncd_loop_study as loops
        groups=loops.FACTORIAL
        self.assertEqual(groups['A'][0],groups['C'][0])
        self.assertEqual(groups['A'][1],groups['B'][1])
        self.assertEqual(groups['D'],(groups['B'][0],groups['C'][1]))
        self.assertEqual(len({groups[k] for k in 'ABCD'}),4)
        self.assertNotEqual(groups['D'],groups['D1'])
        self.assertEqual(groups['B'][1],groups['B0'][1])
        self.assertNotEqual(groups['B'][0],groups['B0'][0])

        from ncd_factorial_score import paired_seed_trials
        def row(target,rank,weak):
            return dict(source=90,target=target,rank=rank,weak=weak)
        roster=[row(4,1,0),row(5,0,1),row(6,2,1),row(7,3,1)]
        self.assertEqual(paired_seed_trials(roster,roster,2)['weak'],2)
        with self.assertRaises(ValueError):paired_seed_trials(roster,roster,1)
        with self.assertRaises(ValueError):paired_seed_trials(roster,[*roster[:-1],row(8,3,1)],2)

        from ncd_factorial_score import historical_controls
        import ncd_common as common
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            for sub in ('score-first','single-edges','final-score','independent-score'):
                (root/sub).mkdir()
            scores=root/'score-first/loop_maps.json';single=root/'single-edges/scores.json'
            common.write_json(scores,{'combined':{'hits':24}});common.write_json(single,{'examples':2})
            identity={str(f):common.sha(f) for f in (scores,single)}
            for sub in ('final-score','independent-score'):common.write_json(root/sub/'report.json',{'evidence':identity})
            previous={'input_hashes':{'legacy_scores':identity[str(scores)]}}
            self.assertEqual(historical_controls(scores,previous)[0],{'hits':24})
            common.write_json(single,{'examples':0})
            with self.assertRaises(ValueError):historical_controls(scores,previous)

    def test_submap_stamp_dual_scoring(self):
        import ncd_common as c
        import ncd_easy as easy
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            c.write_json(folder / 'backend_summary.json',
                         dict(submaps=2, finished=True, skipped_frames=0, loop_edges=0))
            table = folder / 'submaps.csv'
            table.write_text('id,timestamp,raw_x,raw_y,raw_z\n0,1625000000.00,0,0,0\n'
                             '1,1625000040.00,20,0,0\n')
            split = 1625000020000000000
            legacy = easy.freeze_labels(folder, None, split)
            absent = easy.freeze_labels(folder, None, split, stamp_protocol='precise')
            self.assertEqual(absent['nodes'], legacy['nodes'])
            self.assertFalse(absent['roster_ok'])
            self.assertEqual(len(absent['anchor_errors']), 2)
            (folder/'graph_snapshot.txt').write_text(
                '2 0\n1625000000.003 0 0 0 0 0 0 1\n1625000040.003 20 0 0 0 0 0 1\n')
            recovered = easy.freeze_labels(folder, None, split, stamp_protocol='precise')
            self.assertTrue(recovered['roster_ok'])
            self.assertEqual([x['source'] for x in recovered['stamp_records']],
                             ['graph_snapshot_double'] * 2)
            self.assertLessEqual(abs(recovered['nodes'][0][1]-1625000000003000000), 120)
            table.write_text('id,timestamp,raw_x,raw_y,raw_z,stamp_schema,stamp_ns,stamp_source,'
                             'header_ns,correction_ns,clock_domain\n'
                             '0,1625000000.00,0,0,0,2,1625000000003000010,cam0_header,'
                             '1625000000001000010,2000000,imu\n'
                             '1,1625000040.00,20,0,0,2,1625000040003000010,cam0_header,'
                             '1625000040001000010,2000000,imu\n')
            exact = easy.freeze_labels(folder, None, split, stamp_protocol='precise')
            self.assertEqual(exact['nodes'][0][1], 1625000000003000010)
            self.assertTrue(exact['roster_ok'])
            table.write_text(table.read_text().replace(',2000000,imu', ',4000000,imu', 1))
            invalid = easy.freeze_labels(folder, None, split, stamp_protocol='precise')
            self.assertFalse(invalid['roster_ok'])
            self.assertEqual(invalid['anchors']['0'], None)
            self.assertEqual(len(invalid['nodes']), 2)
            table.write_text(table.read_text().replace('4000000,imu','2000000,imu')
                             .replace('0003000010,cam0_header','0004000010,cam0_header')
                             .replace('0001000010,2000000','0002000010,2000000'))
            inconsistent=easy.freeze_labels(folder,None,split,stamp_protocol='precise')
            self.assertFalse(inconsistent['roster_ok'])
            score=easy.score_graph(folder,inconsistent,True,([0],[1,2]))
            self.assertEqual([r['query'] for r in score['queries']],[1,2])
            self.assertEqual(score['U'],2)
            from ncd_loop_study import write_anchor_table
            (folder/'map_anchors.txt').write_text(
                '1625000000.003 0 0 0 0 0 0 1\n1625000040.003 20 0 0 0 0 0 1\n')
            (folder/'camera.csv').write_text('header_ns,sync_ns\n')
            original=table.read_text().splitlines()
            table.write_text(original[0]+'\n'+original[1].replace('4000010','3000010')
                             .replace('2000010','1000009').replace(',2000000,imu',',2000001,imu')+'\n')
            assets=['camera.csv','submaps.csv','graph_snapshot.txt','backend_summary.json']
            receipt=dict(files={k:c.sha(folder/k) for k in assets},params={
                '/laserMapping/time_offset/img_time_offset':.002,'/laserMapping/time_offset/exposure_time_init':0})
            export=folder/'export';export.mkdir()
            (export/'map_anchors.txt').symlink_to(folder/'map_anchors.txt')
            write_anchor_table(export,folder,receipt)
            import csv
            with (export/'submaps.csv').open() as stream: entries=list(csv.DictReader(stream))
            self.assertEqual(len(entries),2)
            self.assertIn('correction',entries[0]['stamp_issue'])
            self.assertEqual(entries[1]['stamp_issue'],'missing or duplicate legacy row')

    def test_odometry_proposal_requires_verified_graph_edge(self):
        from ncd_loop_study import merge_measurements
        good = dict(id='3',target='0',geometry='1',tx='0',ty='0',tz='0',qx='0',qy='0',qz='0',qw='1')
        rejected = dict(good, id='4',geometry='0')
        edges = merge_measurements({'btc':([good],{(3,0):[1.]*36}),
                                   'nearest':([good,rejected],{(3,0):[1.]*36})})
        self.assertEqual(list(edges),[(3,0)])
        self.assertEqual(edges[3,0]['sources'],['btc','nearest'])
        with self.assertRaises(ValueError):
            merge_measurements({'nearest':([good],{})})
        from ncd_easy import count_queries
        score=count_queries({3:{0:True},4:{0:True}},[],True,True,True)
        self.assertEqual(score['H'],0)
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            sensor=root/'sensor'
            (sensor/'submaps').mkdir(parents=True)
            pose='0 0 0 0 0 0 1'
            matrix=' '.join(map(str,np.eye(6).ravel()))
            times=[100+31*i for i in range(5)]
            nodes=''.join('%d %s\n'%(t,pose) for t in times)
            odom=''.join('%d %d 0 %s %s\n'%(i,i+1,pose,matrix) for i in range(4))
            (sensor/'graph_snapshot.txt').write_text('5 4\n'+nodes+odom)
            (sensor/'raw_trajectory.tum').write_text(nodes)
            for i in range(5):
                (sensor/'submaps'/('%d.pcd'%i)).write_text(
                    'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                    'COUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n0 0 0 1\n')
            (root/'marginals.txt').write_text(''.join('%d %d %s\n'%(i,t,matrix) for i,t in enumerate(times)))
            for case,second,expected in [('single','',0),('confirmed','1 3 '+pose+' '+matrix+'\n',2)]:
                (root/'proposals.txt').write_text('.25 .5 5 30 .2\n0 2 '+pose+' '+matrix+'\n'+second+
                                                  '0 4 100 0 0 0 0 0 1 '+matrix+'\n')
                subprocess.run([str(accuracy.BIN/'ncd_loop_graph'),str(sensor),str(root),str(root/case)],
                               check=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
                self.assertEqual(accuracy.c.read_json(root/case/'backend_summary.json')['loop_edges'],expected)
                self.assertIn('4,0,0,0,0',(root/case/'confirmation.csv').read_text())

            rows=['0 4 btc 1 1 accepted 100 0 0 0 0 0 1','1 4 btc 2 1 accepted '+pose,
                  '2 4 btc 3 1 accepted '+pose,'1 4 nearest 1 1 accepted '+pose]
            (root/'proposals.txt').write_text('ranked-v2 .25 .5 5 30 .2\n'+
                ''.join(row+' '+matrix+'\n' for row in rows))
            subprocess.run([str(accuracy.BIN/'ncd_loop_graph'),str(sensor),str(root),str(root/'ranked')],check=True)
            self.assertEqual([r.split(',')[-1] for r in (root/'ranked/selections.csv').read_text().splitlines()[1:]],
                             ['odometry_innovation','selected','after_selection','duplicate_endpoint'])

    def test_paired_loop_repair_report(self):
        from ncd_loop_repair import paired_rows
        from ncd_easy import count_queries
        roster={3:{1:True},4:{1:None}}
        old=count_queries(roster,[],True,True,True)
        new=count_queries(roster,[(1,3,True)],True,True,True)
        paired=paired_rows(old,new)
        self.assertEqual(len(paired),2)
        self.assertEqual((paired[0]['before'],paired[0]['after']),('M','H'))
        self.assertEqual(paired[1]['opportunity'],'U')
        with self.assertRaises(ValueError):
            paired_rows(old,dict(new,queries=new['queries'][:-1]))

    def test_relative_height_and_vertical_support(self):
        from ncd_height_study import increment_errors, vertical_information, pitch_vertical_coupling, front_end_support, height_metrics
        times = np.arange(12, dtype=np.int64)*100000000
        reference = np.arange(12)*.1
        arc = np.arange(12, dtype=float)
        a = increment_errors(times, arc, reference, reference+.3, (1, 5, 10))
        self.assertLess(max(row['p95_m'] for row in a.values()), 1e-12)
        broken = times.copy()
        broken[6:] += 1000000000
        self.assertGreater(increment_errors(broken, arc, reference, reference, (5,))[5]['missing'], 0)
        h = np.eye(6)
        h[1, 5] = h[5, 1] = 1.
        self.assertAlmostEqual(vertical_information(h, [0, 0, 1]), 0.)
        self.assertAlmostEqual(pitch_vertical_coupling(h,np.array([0.,0.,-1.]),np.eye(3)),1.)
        self.assertAlmostEqual(vertical_information(np.eye(6), [0, 0, 1]), 1.)
        with tempfile.TemporaryDirectory() as directory:
            file=Path(directory)/'counts.csv'
            file.write_text('stamp,matches\n113,41\n')
            row=front_end_support(file,0,None)[0]
            self.assertEqual(row['matches_median'],41.)
            self.assertIsNone(row['normal_fraction'])
            self.assertIsNone(row['vertical_information_median'])
            self.assertIn('pitch_coupling',row['missing_reason'])
        empty,held,error=height_metrics(dict(common_ns=[],variants={},reason='missing GT'),None,None,0)
        self.assertIsNone(empty['holdout'])
        self.assertIsNone(empty['increments'][5]['p95_m'])
        self.assertEqual(empty['reason'],'missing GT')

    def test_btc_stage_counts_and_fixed_denominator(self):
        from ncd_btc_study import score_retrieval
        rows = {1: {0: True}, 2: {0: True}, 3: {0: None}, 4: {0: True}}
        traces = {1: ([0, 0], 0, 6, True, 'candidate'),
                  2: ([0], 0, 6, False, 'candidate'),
                  3: ([], -1, 0, False, 'coarse_votes'),
                  4: ([0], -1, 0, False, 'geometry_score')}
        result = score_retrieval(rows, traces)
        self.assertEqual(result['planned'], 4)
        self.assertEqual(result['known_opportunities'], 3)
        self.assertEqual(result['unknown_opportunities'], 1)
        self.assertEqual(result['rough_true'], 3)
        self.assertEqual(result['first_true'], 2)
        self.assertEqual(result['geometry_true'], 1)
        self.assertEqual(result['no_candidate'], {'coarse_votes': 1, 'geometry_score': 1})
        with self.assertRaises(ValueError):
            score_retrieval(rows, {1: traces[1]})
        self.assertEqual(score_retrieval(rows, traces, 7)['triangles_true'], 0)
        from ncd_btc_study import check_seal
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder/'replay.json').write_text('{}')
            seal = dict(capture=str(folder), files={}, bindings={})
            with self.assertRaisesRegex(ValueError, 'source capture'):
                check_seal(folder, folder, seal)
            seal['bindings'][str(folder/'replay.json')] = accuracy.c.sha(folder/'replay.json')
            with self.assertRaisesRegex(ValueError, 'evidence roster'):
                check_seal(folder, folder, seal)

    def test_second_stage_sealed_verdicts(self):
        from score_ncd_stage2 import certified_row, compare_full, verified_run, verify_plan
        times=np.array([1000000000,1100000000])
        truth=accuracy.c.Trajectory(times,np.stack([np.eye(4),np.eye(4)]))
        ident=np.eye(4).tolist()
        work=[dict(tile=0,depth=0,levels=['completed']*3,residual='insufficient remaining points')]
        request=dict(stamps_ns=[int(times[0])],verification=[dict(id=i,relative=ident) for i in range(4)])
        winner=dict(survives=True,pose=np.eye(4).tolist(),verification=[dict(v,success=True,consistent=True,pose=ident,translation_m=0.,rotation_deg=0.) for v in request['verification']])
        row=dict(decision='unique',complete=True,selected_pose=np.eye(4).tolist(),hypotheses=[winner],
                 search_seconds=2.,budget_seconds=30.,work=work)
        fit=dict(usable=False,transform=np.eye(4).tolist(),support=[[0.,0.,0.]])
        self.assertEqual(certified_row(row,request,fit,truth),'UNSCORABLE')
        self.assertEqual(certified_row(row,request,dict(fit,usable=True),truth),'CORRECT')
        with self.assertRaises(ValueError):
            certified_row(dict(row,work=[]),request,dict(fit,usable=True),truth)
        with self.assertRaises(ValueError):
            certified_row(dict(row,hypotheses=[winner,dict(winner,survives=False,verification=[])]),request,fit,truth)
        with self.assertRaises(ValueError):
            certified_row(dict(row,decision='ambiguous'),request,fit,truth)
        offset=np.eye(4);offset[0,3]=25.
        wrong=dict(row,selected_pose=offset.tolist(),hypotheses=[dict(winner,pose=offset.tolist(),verification=[dict(v,pose=offset.tolist()) for v in winner['verification']])])
        self.assertEqual(certified_row(wrong,request,dict(fit,usable=True),truth),'WRONG')
        with self.assertRaises(ValueError):
            certified_row(dict(row,selected_pose=offset.tolist()),request,fit,truth)
        with self.assertRaises(ValueError):
            certified_row(dict(row,complete=False),request,fit,truth)
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            accuracy.c.write_json(folder/'receipt.json',dict(complete=False))
            with self.assertRaises(ValueError):verified_run(folder)
        example=dict(decision='ambiguous',complete=True,correspondences=['0:1:42'],work=work,hypotheses=[],
                     budget_seconds=240.,search_seconds=10.)
        self.assertTrue(compare_full(example,dict(example,search_seconds=5.)))
        self.assertFalse(compare_full(example,dict(example,correspondences=['0:1:24'])))
        for bad in (dict(example,complete=False),dict(example,capacity_truncated=True),
                    dict(example,work=[dict(tile=0,depth=7,levels=['completed'],residual='depth limit')])):
            self.assertFalse(compare_full(bad,bad))
        reasons=[dict(job=0,level=0,stage='result:gravity mismatch')]
        self.assertFalse(compare_full(example,dict(example,stages=reasons)))
        frozen=dict(map='sensor.pcd',parameters={'match_timeout':30},queries=[dict(offset_s=20,verification=[])])
        expected=dict(frozen,cache='warm')
        verify_plan(frozen,expected,'warm',30.,[20])
        for altered in (dict(expected,map='reference.pcd'),dict(expected,cache='cold'),
                        dict(expected,queries=[dict(offset_s=20,gravity=[1,0,0],verification=[])])):
            with self.assertRaises(ValueError):verify_plan(frozen,altered,'warm',30.,[20])
        with self.assertRaises(ValueError):
            verify_plan(frozen,expected,'warm',90.,[20])

    def test_cam0_shift_applied_once(self):
        for offset in (0., accuracy.CAM0_SHIFT):
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'camera.csv'
                path.write_text('header_ns,sync_ns\n100000000000,%d\n' %
                                (100000000000 + round(offset * 1e9)))
                self.assertEqual(accuracy.check_camera(path, offset)['samples'], 1)
                if offset:
                    with self.assertRaises(ValueError):
                        accuracy.check_camera(path, 2 * offset)

    def test_variant_identity_and_retry(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            first = accuracy.attempt_dir(root, 'easy')
            second = accuracy.attempt_dir(root, 'easy')
            self.assertNotEqual(first, second)
            self.assertTrue(first.is_dir())
            a = dict(calibration='cam0', frontend='joint')
            accuracy.check_pair(a, dict(a))
            with self.assertRaisesRegex(ValueError,'unexpected effective'):
                accuracy.compare_parameters({'/laserMapping/camera/fx':100},{'/laserMapping/camera/fx':101},
                                            ['common/direct_bag_path'])
            root_map=root/'map.pcd'
            root_map.write_text('FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n0 0 0\n')
            side=Path(str(root_map)+'.yaml')
            side.write_text('frame_id: map\nunits: m\nversion: v1\ncalibration_id: cam0\ngravity: [0,0,-9.81]\n')
            identity=accuracy.c.map_identity(root_map,'cam0')
            side.write_text(side.read_text().replace('v1','v2'))
            with self.assertRaisesRegex(ValueError,'identity'):
                accuracy.c.map_identity(root_map,'cam0',identity)
            with self.assertRaises(ValueError):
                accuracy.check_pair(a, dict(a, calibration='cam3'))

    def test_paired_height_and_gravity(self):
        t = np.arange(12, dtype=np.int64)*100000000
        p = np.repeat(np.eye(4)[None], len(t), axis=0)
        p[:, :2, 3] = [[0,0],[1,0],[1,1],[0,1]] * 3
        shifted = p.copy()
        shifted[6:, 2, 3] = .12
        truth = accuracy.c.Trajectory(t, p)
        alt = accuracy.c.Trajectory(t[:-1], shifted[:-1])
        report = accuracy.compare_tracks({'base':truth,'variant':alt}, truth,t,t[6])
        v = report['variants']['variant']['holdout']
        self.assertEqual(v['count'], 5)
        self.assertAlmostEqual(v['signed_z_median'], .12)
        self.assertAlmostEqual(v['xy_p95'], 0)
        self.assertEqual(report['missing']['variant'], 1)
        sparse=accuracy.c.Trajectory(t[[0,1,6]],p[[0,1,6]])
        self.assertFalse(scorer.paired_report({'base':truth,'sparse':sparse},truth,t,t[6])['usable'])
        # The stationary capture and both controls share one clipped input and are
        # scored on identical timestamps. A second capture from another bag must fail.
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory)
            (out/'protocol.json').write_text('{}')
            run=out/'stationary-set-test'
            run.mkdir()
            bag=run/'easy-common-start.bag'
            bag.write_bytes(b'synthetic-identity')
            m=dict(files={'easy':'abc'},sequences={'easy':{'bag':'easy'}},split_ns=int(t[6]))
            record=dict(complete=True,protocol=accuracy.c.sha(out/'protocol.json'),source_sha256='abc',
                        start_ns=int(t[0]),bag_sha256=accuracy.c.sha(bag),captures={})
            for case,poses in [('base',p),('shift',shifted),('stationary',p)]:
                path=run/case
                path.mkdir()
                trajectory=path/'raw_trajectory.tum'
                trajectory.write_text(''.join('%.9f %f %f %f 0 0 0 1\n'%(stamp/1e9,*pose[:3,3])
                                               for stamp,pose in zip(t,poses)))
                cap=dict(complete=True,case=case,identity=accuracy.identity(case),protocol=record['protocol'],
                         bag_sha256=record['bag_sha256'],files={trajectory.name:accuracy.c.sha(trajectory)})
                accuracy.c.write_json(path/'replay.json',cap)
                record['captures'][case]=[case,accuracy.c.sha(path/'replay.json')]
            accuracy.c.write_json(run/'stationary.json',record)
            control=scorer.stationary_report(out,m,{'stationary_windows':[[0,1000000000]]},truth,t)
            self.assertEqual(control['verdict'],'PASS')
            bag.write_bytes(b'other')
            with self.assertRaisesRegex(ValueError,'stationary window'):
                scorer.stationary_report(out,m,{'stationary_windows':[[0,1000000000]]},truth,t)

    def test_visual_ablation_same_events(self):
        self.assertTrue(accuracy.same_events(['1,ff,aa'], ['1,ff,aa']))
        self.assertFalse(accuracy.same_events(['1,ff,aa'], ['1,fe,aa']))

        with tempfile.TemporaryDirectory() as directory:
            normal,zero=[Path(directory)/k for k in ('normal','zero')]
            for root,values in ((normal,'2,1,1'),(zero,'0,0,0')):
                root.mkdir()
                (root/'events.csv').write_text('exposure,points,imu\n1,ff,aa\n')
                (root/'state.csv').write_text('visual_matrix,visual_vector,q\n'+values+'\n')
            self.assertTrue(scorer.verified_visual(normal,zero)['comparable'])
            (zero/'events.csv').write_text('exposure,points,imu\n1,ff,bb\n')
            self.assertFalse(scorer.verified_visual(normal,zero)['comparable'])

    def test_missing_gravity_control(self):
        t = np.arange(220, dtype=np.int64)*5000000
        imu = np.zeros((len(t),6))
        imu[:,4] = np.sin(np.arange(len(t)))
        self.assertFalse(accuracy.stationary_prefix(t, imu)['eligible'])
        imu[:,4] = 0
        imu[:,5] = 9.81
        self.assertTrue(accuracy.stationary_prefix(t, imu)['eligible'])

    def test_edge_measurement_vs_weight(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            info=np.eye(6)*5
            info[0,2]=info[2,0]=.125
            matrix=' '.join(map(str,info.ravel()))
            (root/'graph_snapshot.txt').write_text(
                '3 3\n1 0 0 0 0 0 0 1\n2 1 0 0 0 0 0 1\n3 2 0 0 0 0 0 1\n'
                +'0 1 0 1 0 0 0 0 0 1 '+matrix+'\n'
                +'1 2 0 1 0 0 0 0 0 1 '+matrix+'\n'
                +'0 2 1 2.2 .3 .1 0 0 0 1 '+matrix+'\n')
            (root/'raw_trajectory.tum').write_text('1 0 0 0 0 0 0 1\n2 1 0 0 0 0 0 1\n3 2 0 0 0 0 0 1\n')
            track=accuracy.c.read_tum(root/'raw_trajectory.tum')
            ref=scorer.graph_references(root/'graph_snapshot.txt',track)
            self.assertAlmostEqual(ref[0,2][0,3],2.)
            (root/'reference').write_text('0 2 2 0 0 0 0 0 1\n')
            subprocess.run([str(accuracy.BIN/'ncd_graph_study'),str(root),str(root/'reference'),str(root/'solved')],check=True)
            def used(name):return np.loadtxt(root/'solved'/('all_'+name+'.edges'))
            original,quarter,reference=map(used,('original','quarter','reference'))
            np.testing.assert_equal(original[:14],quarter[:14])
            np.testing.assert_equal(original[14:],reference[14:])
            np.testing.assert_equal(quarter[14:],.25*info.ravel())
            np.testing.assert_equal(reference[2:14].reshape(3,4)[:,3],[2.,0.,0.])
            self.assertFalse(np.array_equal(reference[2:14],original[2:14]))

    def test_truth_edge_map_excluded(self):
        with self.assertRaisesRegex(ValueError,'sensor-only'):
            motion.require_sensor_map(Path('diagnostic'),dict(case='reference',complete=True,usable=True))

    def test_static_cohorts_stay_separate(self):
        orig=scorer.ncd_medium.aggregate([],[])
        for ids,status in [(['a','b','a'],'INSUFFICIENT'),(['a','b','c'],'PASS')]:
            attempts=[dict(start=i,verdict='PASS',plan='static') for i in ids]
            attempts.append(dict(start='full',verdict='PASS',plan='full'))
            result=scorer.static_cohorts(orig,dict(eligible=ids,attempts=attempts))
            self.assertIsNone(result['original']['success_rate'])
            self.assertEqual(result['supplement']['eligible'],len(set(ids)))
            self.assertEqual(result['supplement']['verdict'],status)

    def test_anchor_diagnostic_and_accuracy_gate(self):
        t=np.array([1,2,3,4],dtype=np.int64)*accuracy.c.NS
        poses=np.repeat(np.eye(4)[None],4,axis=0)
        truth=accuracy.c.Trajectory(t,poses)
        guess=np.eye(4)
        guess[:2,:2]=[[0,-1],[1,0]]
        guess[0,3]=25.
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            for name in ('raw','optimized'):
                (root/(name+'_trajectory.tum')).write_text(''.join('%d 0 0 0 0 0 0 1\n'%i for i in range(1,5)))
            (root/'submaps.csv').write_text('id,timestamp,raw_x,raw_y,raw_z\n0,1,0,0,0\n1,3,0,0,0\n')
            result=scorer.local_anchor_pair(root,truth,truth,t[1],guess,t[2])
            for lap in ('1','2'):
                np.testing.assert_allclose(result[lap]['error'],[25.,90.])
        fit=dict(transform=np.eye(4).tolist(),support=[[0.,0.,0.]],usable=False)
        self.assertEqual(scorer.old.grade_pose(True,guess,poses[0],fit)['accuracy'],'UNSCORABLE')
        fit['usable']=True
        self.assertEqual(scorer.old.grade_pose(True,guess,poses[0],fit)['accuracy'],'WRONG')
        self.assertEqual(scorer.old.grade_pose(True,poses[0],poses[0],fit)['accuracy'],'CORRECT')

    def test_frozen_comparison_verdicts(self):
        from copy import deepcopy
        h={'holdout':{'abs_z_p95':.12}}
        easy=dict(paired={'usable':True,'variants':{'base':h,'shift':h}},graphs={},maps={'weighted':{'usable':False}},
                  gravity={'stationary_comparison':{'verdict':'INSUFFICIENT'}},visual={'comparable':True})
        official=[dict(offset_s=t,decision='incomplete',complete=False,over_budget_s=.3,hypotheses=[])
                  for t in (20,65,110,155)]
        official[-1].update(decision='rejected',complete=True)
        searches={'original-original':{'queries':official},'original-round_robin':{'queries':official},
                  'candidate-round_robin':{'real_control':{'accuracy':{'accuracy':'UNSCORABLE'}}},
                  'original-recheck':{'queries':[{'decision':'old_candidate_survives'}]}}
        args=[easy,searches,{'control':{'synthetic':'PASS'}},{'original':{'verdict':'INSUFFICIENT'},'supplement':None}]
        first=scorer.conclusions(*args)
        self.assertEqual(first,scorer.conclusions(*deepcopy(args)))
        self.assertEqual(first['real_positive'],'INSUFFICIENT')
        self.assertEqual(first['ruled_out_archived_155'],'FAIL')
        self.assertEqual(first['within_budget_improvement'],'FAIL')
