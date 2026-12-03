import sys
import tempfile
import subprocess
import unittest
from pathlib import Path

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import motion_ncd_study as motion


class HypothesesTests(unittest.TestCase):
    def test_visual_competition_requires_distinguishing_evidence(self):
        import ncd_visual_recheck as visual
        self.assertEqual(visual.visual_decision(True,['support','contradiction']),'unique')
        self.assertEqual(visual.visual_decision(True,['support','unknown']),'ambiguous')
        self.assertEqual(visual.visual_decision(True,['support','support']),'ambiguous')
        self.assertEqual(visual.visual_decision(False,['support']),'incomplete')
        self.assertEqual(visual.visual_decision(True,['unknown','unknown']),'ambiguous')
        rng=np.random.RandomState(71)
        xyz=rng.uniform([-3.,-2.4,3.],[3.,2.4,7.],(250,3))
        descriptors=rng.randint(0,256,(250,32)).astype(np.uint8)
        K=np.array([[310.,0,320],[0,310,240],[0,0,1.]])
        D=np.zeros(4);mask=np.full((480,640),255,np.uint8)
        ids,pixels=visual.visible(xyz,K,D,mask)
        identity=np.eye(4);displaced=np.eye(4);displaced[0,3]=1.4
        for pose,expected in [(identity,'support'),(displaced,'contradiction')]:
            result=visual.pose_evidence(pixels,descriptors[ids],xyz,descriptors,pose,K,D,identity,mask)
            self.assertEqual(result['vote'],expected)
            self.assertGreaterEqual(result['grid_cells'],visual.RULES['min_cells'])
        hidden=visual.pose_evidence(pixels,descriptors[ids],xyz,descriptors,identity,K,D,identity,mask*0)
        self.assertEqual(hidden['vote'],'unknown')

        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            data,reason=visual.load_asset(root,root/'missing.pcd','calibration','sensor',K,D,identity,mask)
            self.assertIsNone(data);self.assertIn('unavailable',reason)
            import ncd_common as common
            for f in ('map','map.yaml','map_anchors.txt','submaps.csv','features.npz'):
                (root/f).write_text('frozen')
            common.write_json(root/'asset.json',dict(map_sha='foreign'))
            self.assertIn('identity mismatch',visual.load_asset(root,root/'map','c','s',K,D,identity,mask)[1])

        from unittest import mock
        import score_ncd_stage2 as stage
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);common.write_json(root/'receipt.json',{})
            q={'offset_s':65,'verification':[dict(id=1,relative=identity.tolist())]}
            raw=dict(offset_s=65,decision='ambiguous',complete=True,
                     hypotheses=[dict(survives=True,pose=identity.tolist())]*2)
            with mock.patch.object(stage,'verified_run',return_value=({'queries':[q],'map':'prior'},[raw],{})), \
                 mock.patch.object(visual.scoring,'sensor_capture',side_effect=ValueError('missing camera clock')):
                visual.check(root,root,root,root/'result')
            result=common.read_json(root/'result/visual.json')['results'][0]
            self.assertEqual(result['visual'],'ambiguous')
            self.assertFalse(result['observation_valid'])
            self.assertIn('clock',result['observation_reason'])
            self.assertEqual([h['vote'] for h in result['places']],['unknown','unknown'])

    def test_visual_report_replays_asset_and_competition(self):
        import copy
        from unittest import mock
        import ncd_visual_recheck as visual

        row=dict(offset_s=65,geometric='ambiguous',visual='ambiguous',visual_resolved=False,
                 places=[{'vote':'unknown','frames':[{'id':72,'header_ns':110}]}],verification_s=.1)
        report=dict(geometry_receipt='geometry',asset='registered asset',bag='Medium',rules=visual.RULES,
                    results=[row],preparation_s=.2,elapsed_s=.3,independent_holdout=None)
        with mock.patch.object(visual,'check',return_value=report):
            timed=copy.deepcopy(report)
            timed.update(preparation_s=2.,elapsed_s=4.)
            timed['results'][0]['verification_s']=1.2
            self.assertEqual(visual.verified_report(None,None,None,timed,{}),timed)
            def change(path,value):
                altered=copy.deepcopy(report)
                parent=altered
                for entry in path[:-1]:parent=parent[entry]
                parent[path[-1]]=value
                with self.assertRaises(ValueError):
                    visual.verified_report(None,None,None,altered,{})
            for key in ('geometry_receipt','asset','bag','rules'):change([key],'foreign')
            change(['results',0,'visual'],'unique')
            change(['results',0,'visual_resolved'],True)
            change(['results',0,'places',0,'frames',0,'id'],73)
            change(['preparation_s'],float('nan'))

    def test_budget_holdout_and_static_certification(self):
        from ncd_budget_score import certify
        for gate in ([.11,.5],[.05,1.01]):
            self.assertIsNone(certify(gate,0,[True,True])['motion_rate'])
        score=certify([.10,1.],0,[True,False,False,True])
        self.assertEqual(score['motion_rate'],.5)
        self.assertIsNone(score['original_static_rate'])
        self.assertIsNone(certify([.10,1.],0,[True,None])['motion_rate'])

        from ncd_budget_score import equivalence
        job=dict(job=0,tile=0,depth=1,parent=-1,target_digest=5,target_points=200,low=[0]*3,high=[1]*3,
                 levels=['completed'],residual='exhausted')
        trial=dict(decision='rejected',complete=True,search_seconds=1,budget_seconds=30,work=[job],hypotheses=[],correspondences=[])
        self.assertTrue(equivalence(trial,trial)['verified'])
        self.assertFalse(equivalence(trial,dict(trial,work=[dict(job,parent=7,target_digest=19)]))['verified'])
        missing=dict(job);del missing['target_digest']
        self.assertIsNone(equivalence(trial,dict(trial,work=[missing]))['verified'])
        without_pairs=dict(trial)
        del without_pairs['correspondences']
        self.assertIsNone(equivalence(trial,without_pairs)['verified'])

    def test_static_roster_requires_both_sealed_inputs(self):
        from unittest import mock
        import ncd_common as c
        import score_accuracy_ncd as scoring
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            baseline=root/'rescored/final/summary.json'
            baseline.parent.mkdir(parents=True)
            historical=root/'research_summary.json'
            c.write_json(baseline,{'localization':{'eligible':0,'successes':0,'success_rate':None}})
            c.write_json(historical,{'stationary':{'covered':1556}})
            protocol=dict(run=str(root),study=str(root),dependencies={str(f):c.sha(f) for f in (baseline,historical)})
            with mock.patch.object(scoring.baseline,'load_manifest',return_value={'starts':[]}):
                self.assertEqual(scoring.read_static(protocol,None,None)['original']['windows'],1556)
                for path in (baseline,historical):
                    original=path.read_bytes()
                    path.write_bytes(original+b' ')
                    with self.assertRaises(ValueError):
                        scoring.read_static(protocol,None,None)
                    path.write_bytes(original)

    def test_frozen_alias_and_positive_controls(self):
        from ncd_loop_repair import challenge_results
        def row(offset,x,good):
            pose=np.eye(4);pose[0,3]=x
            checks=[dict(id=i,success=True,consistent=i!=3 or good) for i in range(4)]
            return dict(offset_s=offset,decision='old_candidate_survives' if good else 'old_candidate_rejected',
                        hypotheses=[dict(pose=pose.tolist(),verification=checks,survives=good)])
        result=challenge_results(row(155,25,False),[row(65,0,True),row(65,35,True)])
        self.assertEqual(result['competition65'],'ambiguous')
        self.assertFalse(result['old155']['survives'])
        self.assertTrue(result['old155_long_baseline_pass'])
        mismatch=row(155,25,False)
        mismatch['hypotheses'][0]['verification'][0]['consistent']=False
        mismatch['hypotheses'][0]['verification'][3]['consistent']=True
        self.assertFalse(challenge_results(mismatch,[row(65,0,True),row(65,35,True)])['old155_long_baseline_pass'])
        with self.assertRaises(ValueError):
            challenge_results(row(155,25,False),[row(65,0,True),row(65,0,True)])

    def test_budget_and_certification_are_independent(self):
        from ncd_loop_repair import budget_results
        cases=[dict(offset=i,complete=j==1,decision='ambiguous' if j==1 else 'incomplete',
                    search_seconds=12. if j==1 else 30.4,budget_seconds=30.) for j,i in enumerate((20,65,110,155))]
        report=dict(official=cases,certified_rate=None)
        result=budget_results(report)
        self.assertEqual((result['planned'],result['complete'],result['within_budget']),(4,1,1))
        self.assertIsNone(result['certification'])
        cases[0]['decision']='unique'
        with self.assertRaises(ValueError): budget_results(report)

    def test_cache_equivalence_and_budget_accounting(self):
        from ncd_motion_stage2 import budget_summary
        subprocess.run([str(motion.study.BIN/'ncd_cache_test')],check=True)
        row=budget_summary(29.,1.5,8.,2.,30.)
        self.assertFalse(row['within_budget'])
        self.assertEqual(row['overrun_seconds'],.5)
        self.assertEqual(row['search_seconds'],30.5)

    def test_long_baseline_competition_and_missing_scan(self):
        from ncd_motion_stage2 import long_anchor
        poses=[np.eye(4) for _ in range(7)]
        for i,p in enumerate(poses): p[0,3]=3*i
        times=np.arange(7)*1000000000
        self.assertEqual(long_anchor(times,poses,0,3,set(),15.,20.)[0],5)
        self.assertIsNone(long_anchor(times,poses,0,3,{5,6},15.,20.))
        self.assertIsNone(long_anchor(times,poses,0,3,set(),15.,4.))
        self.assertEqual(motion.decision(True,[True,True]),'ambiguous')
        self.assertEqual(motion.decision(True,[True,None]),'insufficient')

    def test_blind_retrieval_preserves_distant_runner_up(self):
        from ncd_motion_stage2 import assert_blind_row
        with self.assertRaises(ValueError):
            assert_blind_row({'offset_s':155,'reference_pose':np.eye(4).tolist()})
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            (root/'input.yaml').write_text('nodes:\n  - id: 0\n    reference_pose: []\n')
            proc=subprocess.run([str(motion.study.BIN/'ncd_motion_match'),'--index',str(root/'input.yaml'),
                                 str(root/'bank')],capture_output=True,text=True)
            self.assertEqual(proc.returncode,2)
            self.assertIn('unexpected field in sensor input',proc.stderr)
        subprocess.run([str(motion.study.BIN/'ncd_polar_test')],check=True)

    def test_timeout_keeps_partial_trace(self):
        trace=[dict(job=0,level=0,result='completed'),dict(job=1,level=0,result='timeout'),
               dict(job=2,level=0,result='unvisited')]
        self.assertEqual(motion.coverage(trace),{'completed':1,'timeout':1,'unvisited':1})
        self.assertEqual(motion.decision(False,[True]),'incomplete')
        subprocess.run([str(motion.study.BIN/'ncd_search_trace_test'),'--case','SecondTileTimeout'],check=True)

    def test_hidden_hypothesis_requires_complete_search(self):
        for missing in ('later scale','residual tile'):
            self.assertEqual(motion.decision(False,[True],missing),'incomplete')
        self.assertEqual(motion.decision(True,[True,True]),'ambiguous')
        subprocess.run([str(motion.study.BIN/'ncd_search_trace_test'),'--case','HiddenInResidual'],check=True)

    def test_competing_places_and_late_scan(self):
        nodes=[(i,i*1000000000) for i in range(9)]
        track={t:np.eye(4) for _,t in nodes}
        for i,t in nodes: track[t][0,3]=i
        self.assertEqual(motion.far_anchor(nodes,track,0,{5}),6)
        self.assertEqual(motion.decision(True,[True,False]),'unique')
        self.assertEqual(motion.decision(True,[None]),'insufficient')

    def test_unique_positive_and_alias_control(self):
        self.assertEqual(motion.controls(True,False,True)['synthetic'],'PASS')
        self.assertEqual(motion.controls(False,False,True)['synthetic'],'FAIL')
        self.assertEqual(motion.controls(True,False,True)['real'],'INSUFFICIENT')
        with tempfile.TemporaryDirectory() as tmp:
            report=motion.synthetic_batch(Path(tmp), held_out=False)
        self.assertEqual(report['control']['synthetic'],'PASS')
        self.assertEqual(report['control']['real'],'INSUFFICIENT')
