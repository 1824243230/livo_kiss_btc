import sys
import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml
from generate_localization_fixtures import generate, write_cloud

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import ncd_common as c
import research_ncd as study


class ResearchTests(unittest.TestCase):
    def test_btc_requires_two_unambiguous_independent_views(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            fixtures=root/'fixtures'
            generate(fixtures,731)
            # Use the production writer to create two identical rooms 30 m apart.
            env=dict(os.environ,SA_LIVO_FIXTURE_DIR=str(fixtures),SA_LIVO_TEST_OUTPUT=str(root))
            subprocess.run([str(study.BIN/'btc_relocalization_test'),'--case','repeated_places'],
                           env=env,check=True,capture_output=True)
            prior=root/'btc_repeated/map.pcd'
            source=fixtures/'btc_observable.pcd'
            room=c.read_cloud(source)
            cfg=yaml.safe_load((study.PACKAGE/'config/localization.yaml').read_text())['localization']
            cfg['btc_index_path']='auto'
            checks={}
            # From the centre, only one room is visible. Moving right or left
            # reveals part of the neighbour and distinguishes the two places.
            for i,dx in enumerate((1.2,2.4,12.,13.,-13.),1):
                points=np.vstack([room,room+[np.sign(dx)*30.,0.,0.]])-[dx,0.,0.]
                points=points[np.linalg.norm(points,axis=1)<cfg['query_radius']]
                path=root/f'view{i}.pcd'
                write_cloud(path,[tuple(p) for p in points])
                delta=np.eye(4)
                delta[0,3]=dx
                checks[i]=dict(id=i,cloud=str(path),relative=delta.tolist())
            pairs=[(1,2),(3,4),(3,1),(3,5)]
            rows=[dict(offset_s=i,cloud=str(source),gravity=[0,0,-1],verification=[checks[a],checks[b]])
                  for i,(a,b) in enumerate(pairs)]
            plan=root/'plan.json'
            c.write_json(plan,dict(map=str(prior),calibration_id='validation',parameters=cfg,queries=rows))
            out=root/'results.yaml'
            subprocess.run([str(study.BIN/'ncd_motion_match'),str(plan),str(out)],check=True,capture_output=True)
            tied,unique,one_view,conflict=yaml.safe_load(out.read_text())
            for row in (tied,one_view,conflict):
                self.assertEqual(row['reason'],'ambiguous independent verification',row)
                self.assertFalse(row['geometry_pass'])
                self.assertNotIn('pose',row['candidate'])
            self.assertTrue(unique['geometry_pass'],unique)
            self.assertEqual(len(unique['hypotheses']),2)
            self.assertLess(np.linalg.norm(np.array(unique['candidate']['pose'])[:3,3]),.1)

    def test_window_motion_and_imu(self):
        t=np.arange(411,dtype=np.int64)*100_000_000
        poses=np.repeat(np.eye(4)[None],len(t),axis=0)
        poses[:,0,3]=t/c.NS
        truth=c.Trajectory(t,poses)
        imu_t=np.arange(0,t[-1]+1,5_000_000)
        imu=np.zeros((len(imu_t),6))
        imu[:,5]=9.81
        cfg=dict(stationary_seconds=1,stationary_translation=.05,stationary_rotation_deg=1,
                 gyro_max=.05,gyro_std_max=.01,acc_std_max=.15)
        report=study.stationarity(truth,truth,imu_t,imu,cfg)
        self.assertEqual(report['windows'],61)
        self.assertAlmostEqual(report['metrics']['translation_m']['min'],1.)
        self.assertEqual(report['geometry_pass'],0)
        self.assertEqual(report['imu_pass'],61)
        self.assertEqual(report['joint_pass'],0)

    def test_axis_residuals_and_ablation(self):
        times=np.arange(8,dtype=np.int64)*100_000_000
        poses=np.repeat(np.eye(4)[None],len(times),axis=0)
        poses[:,:2,3]=[[0,0],[2,0],[2,2],[0,2]]*2
        shifted=poses.copy()
        shifted[4:,:3,3]+=[.3,.4,1.2]
        values=study.axis_report(c.Trajectory(times,shifted),c.Trajectory(times,poses),times[4])
        self.assertEqual(values['holdout']['count'],4)
        for key,expected in [('xy_m',.5),('abs_z_m',1.2),('xyz_m',1.3),('rotation_deg',0)]:
            self.assertAlmostEqual(values['holdout']['p95'][key],expected)
        self.assertEqual(study.ablation_ids('single_12_35'),[[12,35]])

    def test_disjoint_motion_plan(self):
        nodes=[(i,i*c.NS) for i in range(10)]
        plan=study.motion_plan(nodes,0,[2,3,7,9])
        self.assertEqual(plan[0]['ids'],[2,3,4])
        self.assertIn('reason',plan[1])
        self.assertEqual(plan[2]['ids'],[7,8,9])
        self.assertIn('reason',plan[3])

    def test_motion_accuracy_gate(self):
        estimate=np.eye(4); estimate[0,3]=2
        truth=np.eye(4)
        fit=dict(transform=np.eye(4).tolist(),usable=False,support=[[0,0,0]])
        row=study.grade_pose(True,estimate,truth,fit)
        self.assertEqual(row['accuracy'],'UNSCORABLE')
        self.assertEqual(row['diagnostic_error'],[2.,0.])
        fit['usable']=True
        self.assertEqual(study.grade_pose(True,estimate,truth,fit)['accuracy'],'WRONG')
        fit['support']=[[10,0,0]]
        self.assertEqual(study.grade_pose(True,estimate,truth,fit)['accuracy'],'UNSCORABLE')

    def test_frozen_alignment_rejects_replacement(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            path=root/'alignment.json'
            c.write_json(path,dict(usable=False,reason='holdout failed'))
            frozen={'alignment.json':c.sha(path)}
            self.assertFalse(study.archived_alignment(root,frozen)['usable'])
            c.write_json(path,dict(usable=True,transform=np.eye(4).tolist()))
            with self.assertRaisesRegex(ValueError,'alignment.json'):
                study.archived_alignment(root,frozen)

    def test_missing_variant_keeps_other_trajectories(self):
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp); folder=base/'study/easy'
            (folder/'ablation').mkdir(parents=True)
            (base/'on').mkdir()
            edges='a,b,loop\n0,2,1\n'
            for p in (folder,base/'on'): (p/'graph_edges.csv').write_text(edges)
            times=np.arange(8)*100_000_000
            poses=np.repeat(np.eye(4)[None],8,axis=0)
            poses[:,:2,3]=[[0,0],[1,0],[1,1],[0,1]]*2
            files={'graph_edges.csv':c.sha(folder/'graph_edges.csv')}
            for name in ('raw_trajectory.tum','optimized_trajectory.tum','ablation/none.tum','ablation/all.tum'):
                path=folder/name
                path.write_text(''.join('%.1f %f %f 0 0 0 0 1\n'%(t/c.NS,*p[:2,3]) for t,p in zip(times,poses)))
                files[name]=c.sha(path)
            files['ablation/single_0_2.tum']='missing'
            c.write_json(folder/'replay.json',dict(complete=True,files=files))
            report=study.easy_diagnostics(base,folder.parent,{'split_ns':times[4]},c.Trajectory(times,poses))
            self.assertIn('reason',report['variants']['single_0_2'])
            self.assertEqual(report['variants']['all']['holdout']['count'],4)

    def test_missing_verification_cloud_keeps_other_queries(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            medium=root/'medium'
            (medium/'submaps').mkdir(parents=True)
            attempt=root/'search'
            attempt.mkdir()
            c.write_json(root/'protocol.json',{'version':1})
            files,plan,results={},[],[]
            for index,offset in enumerate(study.OFFSETS):
                ids=list(range(3*index,3*index+3))
                for ident in ids:
                    name='submaps/%d.pcd'%ident
                    (medium/name).write_text('sealed input '+str(ident))
                    files[name]=c.sha(medium/name)
                plan.append(dict(offset_s=offset,ids=ids,stamps_ns=[c.NS]))
                results.append(dict(offset_s=offset,geometry_pass=True,candidate=dict(success=True,pose=np.eye(4).tolist()),
                                    verification=[dict(id=i,consistent=True) for i in ids[1:]]))
            c.write_json(medium/'replay.json',dict(complete=True,files=files))
            c.write_json(attempt/'queries.json',dict(queries=plan))
            (attempt/'results.yaml').write_text(yaml.safe_dump(results))
            seal=dict(attempt='search',plan=c.sha(attempt/'queries.json'),results=c.sha(attempt/'results.yaml'),
                      protocol=c.sha(root/'protocol.json'),replay=c.sha(medium/'replay.json'))
            (medium/'submaps/2.pcd').unlink()
            out=study.scored_queries(root,None,dict(usable=False),seal)
            self.assertEqual((out['planned'],out['geometry_verified'],out['unscorable']),(4,3,4))
            self.assertIn('2.pcd',out['queries'][0]['evidence_issue'])

    def test_native_motion_verification(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            data=root/'fixtures'
            generate(data,731)
            source=data/'query.pcd'
            xyz=c.read_cloud(source)
            cfg=yaml.safe_load((study.PACKAGE/'config/localization.yaml').read_text())['localization']
            row=dict(offset_s=20,cloud=str(source),gravity=[0,0,-1],verification=[])
            for i in (1,2):
                delta=np.eye(4)
                delta[0,3]=.15*i
                path=root/('future%d.pcd'%i)
                write_cloud(path,[tuple(p) for p in xyz[i::2]-delta[:3,3]])
                row['verification'].append(dict(id=i,cloud=str(path),relative=delta.tolist()))
            bad=dict(row,offset_s=65,verification=[row['verification'][0]]*2)
            req=root/'queries.json'
            c.write_json(req,dict(map=str(data/'observable.pcd'),calibration_id='validation',
                                  parameters=cfg,queries=[row,bad]))
            out=root/'result.yaml'
            subprocess.run([str(study.BIN/'ncd_motion_match'),str(req),str(out)],check=True,capture_output=True)
            good,duplicate=yaml.safe_load(out.read_text())
            self.assertTrue(good['geometry_pass'],good)
            self.assertEqual([v['id'] for v in good['verification']],[1,2])
            ref=np.array(json.loads((data/'labels.json').read_text())['T_map_query'])
            dx,angle=c.errors(ref,np.array(good['candidate']['pose']))
            self.assertLess(dx,.1)
            self.assertLess(angle,2)
            self.assertFalse(duplicate['geometry_pass'])
            self.assertIn('reused',duplicate['reason'])
