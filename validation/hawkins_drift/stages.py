"""Offline-only adjudication of 205 s. Score the same nominated hypothesis at each stage."""
import json
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).parent/'diagnosis'))
from drift import check_seal, read, extrinsics, Reference, REFERENCE, digest, require, c
from score_degenerate import Outbound


def pose(x):
    return c.pose(x[:3],x[3:])


def analyze(root):
    check_seal(root)
    results=read(root/'results.json')
    require(results['reference_sha256']==digest(REFERENCE),'reference changed')
    truth=Reference(REFERENCE)
    prior=Outbound(root/'mapping/C5/mapping/optimized_trajectory.tum',truth)
    start='motion_205'
    folder=root/'localization/C5/L6/localization'/start
    T=np.linalg.inv(extrinsics(folder))
    with (folder/'verification.jsonl').open() as stream:
        rows=[json.loads(s) for s in stream]
    for attempt in results['localization']['trials'][start]['candidates']['prefix']:
        votes=[j for j in rows if j['attempt']==attempt['attempt'] and j['event']=='compare']
        print(root.name,'attempt',attempt['attempt'],'comparisons',len(votes))
        if not votes:continue
        require(all(v['winner_without_far']==-1 for v in votes),'no-evidence control won')
        nominations=[v for v in votes if v.get('nominee',-1)>=0]
        if not nominations:
            print('no nomination')
            continue
        j=nominations[0]
        i=j['nominee']
        anchor=pose(j['hypotheses'][i]['pose'])
        require(np.allclose(anchor,pose(votes[0]['hypotheses'][i]['pose'])),'anchor changed')
        def stage(label,stamp,lidar):
            ref=truth.at(c.ns(stamp))
            e=c.errors(ref,prior.transform@lidar@T)
            print(label, 'time_s m deg', np.round([stamp-j['anchor_stamp'],*e],5))
            return e
        print('first nominee',i,'excluded',j['hypotheses'][i]['excluded_places'],'fit status',j['fit_reason'])
        initial=stage('anchor',j['anchor_stamp'],anchor)
        require(abs(initial[0]-attempt['candidates'][i]['translation_m'])<1e-5,'incorrect launch score')
        stage('first',votes[0]['stamp'],anchor@pose(votes[0]['relative']))
        pred=anchor@pose(j['relative'])
        stage('nomination',j['stamp'],pred)
        if j.get('fit_pose') is not None:
            fit=pose(j['fit_pose'])
            stage('first fit',j['stamp'],fit)
            print('correction m deg',np.round(c.errors(anchor@pose(j['fit_motion']),fit),5))
        else:print('no pose from first fit')


if __name__=='__main__':
    for arg in sys.argv[1:]:
        analyze(Path(arg).resolve())
