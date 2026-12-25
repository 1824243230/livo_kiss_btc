"""RC2 clock and signed relative displacement tests without a local dataset."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_hawkins import score
from test_hawkins_geometry_audit import GeometryAudit


def trajectory(stamps, speed):
    t = (stamps-stamps[0])*1.e-9
    return stamps, np.column_stack((speed*t, t*0, t*0)), Rotation.from_rotvec(np.zeros((len(t), 3)))


class CorridorScores(unittest.TestCase):
    def setUp(self):
        self.times = np.arange(1385, dtype=np.int64)*201720000
        self.ref = trajectory(self.times, 2.)

    def test_clocks_and_longitudinal_drift(self):
        for lio, count, matched in [(True, 2735, 1367), (False, 2756, 1366)]:
            with self.subTest(lio=lio):
                stamps = np.linspace(self.times[-matched], self.times[-1], count, dtype=np.int64)
                estimate = trajectory(stamps, 2.1)
                result = score(self.ref, estimate, lio)
                self.assertEqual(result['matched'], matched)
                for name in ('ax_95', 'ax_150', 'rpe20_rmse_m'):
                    self.assertAlmostEqual(result[name], .1*99*.20172, places=7)
                with self.assertRaises(ValueError):
                    score(self.ref, estimate, not lio)
                with self.assertRaises(ValueError):
                    score(self.ref, trajectory(stamps[1:], 2.), lio)

    def test_reject_internal_gap(self):
        stamps = np.linspace(self.times[-1367], self.times[-1], 2735, dtype=np.int64)
        stamps[500] = stamps[499] + 1
        with self.assertRaises(ValueError):
            score(self.ref, trajectory(stamps, 2.), True)


class Recovery(unittest.TestCase):
    def test_recovery_manifest_isolation(self):
        import tempfile
        from pathlib import Path
        import hawkins_recovery as h
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            files = {k: root/k for k in ['config', 'bag', 'mask', 'node']}
            for k, p in files.items():
                p.write_text(k)
            out = root/'output'
            h.freeze(out, files)
            saved = (out/'manifest.json').read_bytes()
            self.assertTrue(h.check(out, files))
            for k, p in files.items():
                p.write_text(k+'x')
                with self.assertRaises(ValueError):
                    h.check(out, files)
                p.write_text(k)
            with self.assertRaises(FileExistsError):
                h.freeze(out, files)
            self.assertEqual(saved, (out/'manifest.json').read_bytes())
            with self.assertRaises(ValueError):
                h.check(out, dict(files, clock=files['bag']))

    def test_first_publication_identity(self):
        import hawkins_recovery as h
        a = np.array([[1.,2.,3.,0.,0.,0.,1.]])
        self.assertTrue(h.same_poses(a,a*[1,1,1,-1,-1,-1,-1]))
        self.assertFalse(h.same_poses(a,-a))
        for n in (1, 2756):
            rows = [dict(source_ns=i+1, digest=str(i), stream_seq=i+1, pose=[0]*6+[1],
                         cov=[0]*36, received=i+100) for i in range(n)]
            h.check_stream(rows, rows, n)
            for bad in (rows[:-1], rows+[rows[-1]], [dict(rows[0], digest='bad')]+rows[1:],
                        [dict(rows[0], source_ns=0)]+rows[1:], [dict(rows[0], pose=[np.nan]*7)]+rows[1:]):
                with self.assertRaises(ValueError):
                    h.check_stream(rows, bad, n)

    def test_unrounded_target_and_latency(self):
        import hawkins_recovery as h
        self.assertTrue(h.target(.1))
        self.assertIs(h.target(np.float64(.1)),True)
        self.assertFalse(h.target(np.nextafter(.1, 1.)))
        t = np.arange(2800, dtype=np.int64)*100000000 + 1
        self.assertTrue(h.latency(t,t+99999999)['passed'])
        self.assertFalse(h.latency(t,t+100000000)['passed'])
        self.assertFalse(h.latency(t,np.r_[t[:-1],t[-1]+1000000001])['passed'])
        for invalid in ([], t-1, t[:-1]):
            with self.assertRaises(ValueError):
                h.latency(t, invalid)


    def test_ablation_tradeoff(self):
        import hawkins_recovery as h
        baseline = dict(ate_rmse_m=.5, ax_95=.9, ax_150=.8, rpe1_rmse_m=.18, rpe20_rmse_m=.25)
        rows = {f'{g}-{n}':dict(baseline) for g in h.STAGES for n in (1,2)}
        self.assertFalse(h.compare(rows)['regressions'])
        rows['J-2'].update(ate_rmse_m=.08, rpe1_rmse_m=.181)
        result = h.compare(rows)
        self.assertIn('rpe1_rmse_m',result['regressions']['J-2'])
        self.assertEqual(result['independent_sequences'],1)
        del rows['I-1']
        with self.assertRaises(ValueError):
            h.compare(rows)
        stamps = np.arange(1385, dtype=np.int64)*201720000
        ref = trajectory(stamps, 2.)
        other = trajectory(np.linspace(stamps[-1366], stamps[-1], 2756, dtype=np.int64), 2.1)
        self.assertAlmostEqual(h.independent_score(ref,other)['rmse_check'],score(ref,other)['ate_rmse_m'])

    def test_regression_blocks_default_even_when_target_met(self):
        import contextlib
        import io
        import json
        from pathlib import Path
        import tempfile
        from unittest.mock import patch
        import hawkins_recovery as h

        # Hold every other recommendation gate open and exercise verify's
        # real comparison, including a regression on just one repetition.
        rows = {f'{g}-{i}': dict(ate_rmse_m=.09, ax_95=.1, ax_150=.1,
                                 rpe1_rmse_m=.01, rpe20_rmse_m=.02,
                                 selected_laser=1, selected_visual=1,
                                 passed=True, accuracy=True)
                for g in h.STAGES for i in (1, 2)}
        evidence = dict(equal=True, prefix=77, changed=list(h.TOPICS))
        wall = dict(diagnostic_available=True, legs={k: dict(conflict=False)
                    for k in ('outbound', 'return')})
        with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as stack:
            root = Path(tmp)
            (root/'causality').mkdir()
            (root/'causality/check.json').write_text(json.dumps(evidence))
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            stack.enter_context(patch('evaluate_hawkins.load', return_value=None))
            stack.enter_context(patch('hawkins_geometry_audit.audit', return_value=wall))
            stack.enter_context(patch.object(h, 'sha', return_value=
                'e4b6d79ac500d517dbb88c8933df31ca6b0bffb2fdf5e5988456be81f7280b64'))
            stack.enter_context(patch.object(h, 'registered_parameters', return_value={}))
            stack.enter_context(patch.object(h, 'parity', return_value=True))
            stack.enter_context(patch.object(h, 'prefix_evidence', return_value=evidence))
            stack.enter_context(patch.object(h, 'trial', side_effect=lambda p, *_: (rows[p.name], None)))
            self.assertTrue(h.verify(root, list(h.STAGES))['recommend_default'])
            rows['J-2'].update(ate_rmse_m=.08, ax_150=.11)
            result = h.verify(root, list(h.STAGES))
            self.assertTrue(result['realtime_target'])
            self.assertFalse(result['recommend_default'])
            self.assertEqual(result['regressions'], {'J-2': ['ax_150']})


    def test_sealed_event_ledger(self):
        import hawkins_recovery as h
        from pathlib import Path
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            obs = p/'observer.jsonl'
            obs.write_text('first\nsecond\n')
            h.dump(p/'sealed.json', {obs.name:h.sha(obs)})
            h.validate_seal(p,{obs.name})
            obs.write_text('first\n')
            with self.assertRaises(ValueError):
                h.validate_seal(p,{obs.name})
            with self.assertRaises(ValueError):
                h.validate_seal(p,{'omitted.csv'})

    def test_signed_covariance_parity(self):
        import hawkins_recovery as h
        t = np.arange(2)
        x = np.array([[0.,0.,0.,1.,0.,0.,0.]]*2)
        v = np.ones((2,36))
        data = t,x,v,[1,1]
        self.assertTrue(h.parity(data, (t,-x,v,[1,1])))
        self.assertFalse(h.parity(data, (t,x,v*1.00001,[1,1])))
        self.assertFalse(h.parity(data, (t,x,v,[1,0])))


    def test_commit_binding(self):
        import hawkins_recovery as h
        state = dict(kind='state',session='abc',epoch=0,generation=1,base_ns=123,
                     valid=True,pending=False,continuous=True,state_seq=1)
        pub = dict(state,kind='publish',source_ns=123,topic=h.ODOM)
        tf = dict(pub,topic='/tf')
        h.bind_states([state,pub,tf],1)
        for invalid in ([pub,tf],[state,pub,state,tf],[pub,state,tf],
                        [state,dict(pub,epoch=1),tf],[state,pub],[state,pub,dict(tf,source_ns=42)]):
            with self.assertRaises(ValueError):
                h.bind_states(invalid,1)



class CorridorBatch(unittest.TestCase):
    def test_corridor_frozen_prefix(self):
        import tempfile
        from pathlib import Path
        import hawkins_corridor_lio as cli
        self.assertEqual(cli.parameters('P0'), {})
        self.assertEqual(cli.parameters('B'), {})
        self.assertEqual(cli.parameters('Z'), {'mode': 'combined', 'zero_visual': True})
        with self.assertRaises(ValueError):
            cli.parameters('V24')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            obj = root/'lib.so'
            obj.write_bytes(b'one')
            files = {'lib': obj}
            cli.freeze(root/'P0', files)
            cli.check(root/'P0', files)
            with self.assertRaises(FileExistsError):
                cli.freeze(root/'P0', files)
            obj.write_bytes(b'two')
            with self.assertRaises(ValueError):
                cli.check(root/'P0', files)

    def test_corridor_attribution(self):
        import corridor_score as c
        self.assertAlmostEqual(c.axis_error([1,0,0],[-1,0,0]),0.)
        self.assertAlmostEqual(c.axis_error([1,0,0],[0,0,1]),90.)
        with self.assertRaises(ValueError):
            c.axis_error([0,0,0],[0,0,1])
        from corridor_holdout import estimate_shift
        rng=np.random.default_rng(162)
        ref=rng.normal(size=(80,5))*.15
        ref[:,3]=rng.normal(size=len(ref))*25
        ref[:,4]=np.arange(len(ref))%4
        shifted=ref.copy()
        shifted[:,0]+=.12
        for mode in (True,False):
            self.assertAlmostEqual(estimate_shift(ref,shifted,np.array([1.,0.,0.]),mode)[0],.12)
            self.assertAlmostEqual(estimate_shift(ref,shifted,np.array([-1.,0.,0.]),mode)[0],-.12)
            self.assertIsNone(estimate_shift(ref,shifted+20,np.array([1.,0.,0.]),mode))
        low=dict(ate_rmse_m=.09,ax_95=.04,ax_150=.05,rpe1_rmse_m=.05,rpe20_rmse_m=.06,
                 backlog=False,p95_ms=99.)
        high={k:v*2 if k!='backlog' else False for k,v in low.items()}
        matrix={f'{g}-{n}':dict(low if g in ('F','Z') else high)
                for n in (1,2) for g in ('P0','B','S','C','H','K','I','F','Z0','Z')}
        self.assertTrue(c.verdict(matrix)['laser_independent'])
        matrix['Z-2']['ax_150']=.11
        self.assertFalse(c.verdict(matrix)['laser_independent'])
        self.assertFalse(c.verdict(matrix)['default_eligible'])
        matrix['F-1']['p95_ms']=100.
        self.assertFalse(c.verdict(matrix)['target'])
        del matrix['P0-1']
        with self.assertRaises(ValueError):
            c.verdict(matrix)

    def test_corridor_first_publish(self):
        import hawkins_corridor_lio as cli
        self.assertEqual(cli.groups('P0'), ['P0'])
        self.assertEqual(len(cli.groups('all')), 10)
        self.assertFalse(cli.passed([dict(ate_rmse_m=.1, p95_ms=100, backlog=False)]*2))
        self.assertTrue(cli.passed([dict(ate_rmse_m=.1, p95_ms=99, backlog=False)]*2))
        self.assertFalse(cli.passed([dict(ate_rmse_m=.1, p95_ms=99, backlog=False)]))

if __name__ == '__main__':
    unittest.main()
