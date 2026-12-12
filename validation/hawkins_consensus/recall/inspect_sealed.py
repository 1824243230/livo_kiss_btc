"""Read-only adjudication of candidate selection versus publication. No online use."""
from collections import Counter
from pathlib import Path
import json
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'hawkins_v2'))
from run_degenerate import check_seal, read, require, digest
from score_degenerate import c, Reference, REFERENCE, Outbound


def pose(x):
    return c.pose(x[:3], x[3:])


def analyze(root):
    check_seal(root)
    result = read(root/'results.json')
    require(result['reference_sha256']==digest(REFERENCE),'reference drift')
    data = result['localization']
    truth = Reference(REFERENCE)
    prior = Outbound(root/'mapping/C5/mapping/optimized_trajectory.tum', truth)
    for name, trial in data['trials'].items():
        print(name, 'global', trial['metrics']['verdict'], 'local', trial['local_metrics']['verdict'],
              'poses', len(trial['pose_errors']), 'wrong', trial['wrong_count'],
              'overflows', trial['input_overflow'], 'correct seconds', trial['longest_correct_s'])
        if trial['pose_errors']:
            d = [e['translation_m'] for e in trial['pose_errors']]
            print('  min/median/max translation', np.round([min(d),np.median(d),max(d)],4))
        folder = root/'localization/C5/L6/localization'/name
        params = read(folder/'params.json')
        imu_lidar = np.eye(4)
        imu_lidar[:3,:3] = np.reshape(params['/laserMapping/extrin_calib/extrinsic_R'],(3,3))
        imu_lidar[:3,3] = params['/laserMapping/extrin_calib/extrinsic_T']
        lidar_imu = np.linalg.inv(c.rigid(imu_lidar))
        def error_at(stamp, transform):
            ref = truth.at(c.ns(stamp))
            require(ref is not None,'unscorable propagated scan')
            return c.errors(ref,prior.transform@transform@lidar_imu)
        with (folder/'verification.jsonl').open() as stream:
            entries = [json.loads(line) for line in stream]
        for attempt in trial['candidates']['prefix']:
            rows = [j for j in entries if j['attempt']==attempt['attempt']]
            votes = [j for j in rows if j['event']=='compare']
            if not votes:
                continue
            require(len({j['scan_id'] for j in votes})==len(votes), 'duplicate vote')
            require(all(j['winner_without_far']==-1 for j in votes), 'control decided')
            require(len({(j['session'],j['epoch'],j['propagation_version']) for j in votes})==1, 'changed session')
            print('  attempt', attempt['attempt'], len(votes), 'independent comparisons', 'control rejected all')
            # Is a globally correct launch pose still correct by the time
            # even the first comparison can run? Never feed this check back.
            for i,item in enumerate(attempt['candidates']):
                if not item['correct']:
                    continue
                errors = np.asarray([error_at(j['stamp'],pose(j['hypotheses'][i]['pose'])@pose(j['relative']))
                                     for j in votes])
                print('  qualified anchor', i,
                      'first comparison age',round(votes[0]['stamp']-votes[0]['anchor_stamp'],3),
                      'propagated m/deg',np.round(errors[0],4), 'best m',round(min(errors[:,0]),4),
                      'qualified snapshots',np.sum((errors[:,0]<=.5)&(errors[:,1]<=5.)))
            samples = [j for j in votes if j.get('nominee',j['winner'])>=0]
            print('  nominations', Counter(j.get('nominee',j['winner']) for j in samples),
                  'fit status', Counter(j.get('fit_reason','no preview') for j in samples))
            for j in samples:
                i = j.get('nominee',j['winner'])
                h = j['hypotheses'][i]
                require(h['visual']!='conflict' and h['reverse_excluded'] and h['strong_scans']>=2 and
                        h['excluded_places']==len(j['hypotheses'])-1, 'missing exclusion')
                if 'nominee' in j:
                    require((j['winner']==i)==(j['fit_reason']=='verified'),'preview and decision disagree')
                scored = attempt['candidates'][i] if i<len(attempt['candidates']) else None
                if j is samples[0] or j is samples[-1] or j['winner']>=0:
                    print('  nominee', i, 'anchor age', round(j['stamp']-j['anchor_stamp'],3),
                          'exclusions',h['excluded_places'],'strong scans',h['strong_scans'],
                          'anchor m/deg', (round(scored['translation_m'],4),round(scored['rotation_deg'],4)) if scored else None)
                    predicted=pose(h['pose'])@pose(j['relative'])
                    ref=truth.at(c.ns(j['stamp']))
                    k,sep=prior.nearest(ref)
                    local=prior.reference[k]@np.linalg.inv(prior.poses[k])
                    print('  propagated global m/deg',np.round(error_at(j['stamp'],predicted),4),
                          'local',np.round(c.errors(ref,local@predicted@lidar_imu),4),
                          'outbound global',np.round(c.errors(prior.reference[k],prior.transform@prior.poses[k]),4),
                          'separation m',round(sep,3))
            fits=[j for j in samples if j.get('fit_rmse') is not None]
            if fits:
                for field in ('fit_inliers','fit_overlap','fit_rmse'):
                    print(' ',field,'min/max',min(j[field] for j in fits),max(j[field] for j in fits))
            winners = [j for j in samples if j['winner']>=0]
            decisions = [j for j in rows if j['event']=='decision']
            require(len(winners)==len(decisions)<=1,'unexpected decision')
            if winners:
                anchor = pose(winners[0]['hypotheses'][winners[0]['winner']]['pose'])
                require(np.allclose(anchor,pose(decisions[0]['pose'])), 'changed candidate')
            for j in rows:
                if j['event'] in ('decision','final','handoff','recovery','cancel'):
                    print(' ',j['event'],round(j['stamp']-j['anchor_stamp'],3),j['reason'][:90])
                if j['event']=='final':
                    require(decisions and j['scan_id']*1.e-9>=decisions[0]['stamp']-1.e-6, 'reused scan')
                if 'fit_motion' not in j or j['fit_pose'] is None:
                    continue
                relative = pose(j['fit_motion'])
                fit = pose(j['fit_pose'])
                source = anchor if j['event']=='final' else pose(j['hypotheses'][j['nominee']]['pose'])
                d,a = c.errors(source@relative,fit)
                delta,_ = c.errors(source,fit@np.linalg.inv(relative))
                print('  GICP',round(j['stamp']-j['anchor_stamp'],3),j['fit_reason'],
                      'inliers/overlap/rmse',j['fit_inliers'],round(j['fit_overlap'],4),j['fit_rmse'],
                      'motion m',round(np.linalg.norm(relative[:3,3]),3),
                      'correction m/deg, anchor m',np.round([d,a,delta],4),
                      'fit global m/deg',np.round(error_at(j['stamp'],fit),4))
            if any(j['event']=='recovery' for j in rows):
                clean=[j for j in rows if j['event']=='final' and j['reason']=='accepted']
                require(len(clean)==2 and clean[1]['scan_id']>clean[0]['scan_id'],'missing independent finals')


if __name__=='__main__':
    analyze(Path(sys.argv[1]).resolve())
