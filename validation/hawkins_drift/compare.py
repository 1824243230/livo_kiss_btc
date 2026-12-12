"""Compare two sealed Hawkins runs. Keep global score separate from map-relative fit."""
from pathlib import Path
import sys
import json
from collections import Counter
import numpy as np
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'hawkins_v2'))
from run_degenerate import check_seal,require,read,TRIALS


def analyze(root):
    check_seal(root)
    scores=read(root/'results.json')
    maps=scores['maps']
    print(root.name, 'performance',scores['performance_met'], 'exit',scores['exit'])
    for label,m in maps.items():
        g=m['fit']
        s=g['translation_m']
        r=m['rpe_s']['30']['translation_m']
        print(label,'rmse, p95, angle p95, endpoint m/deg, RPE30 rmse/p95',
              np.round([s['rmse'],s['p95'],g['rotation_deg']['p95'],*g['endpoint_relative_error_m_deg'],
                        r['rmse'],r['p95']],5))
    loc=scores['localization']
    print('passed,wrong,overflows',loc['passed'],loc['wrong_count'],loc['overflows'])
    for name in TRIALS:
        trial=loc['trials'][name]
        folder=root/'localization/C5/L6/localization'/name
        print(name,trial['metrics']['verdict'],trial['local_metrics']['verdict'],
              'published',len(trial['pose_errors']),'wrong',trial['wrong_count'],'peak_lag',round(trial['progress_lag_s']['max'],4),
              'longest',trial['longest_correct_s'],'tail',trial['fixed_tail']['valid_fraction'])
        if trial['pose_errors']:
            d=[t['translation_m'] for t in trial['pose_errors']]
            print('   published min/median/max',np.round([min(d),np.median(d),max(d)],4),'first_wrong',trial['first_wrong'])
        with (folder/'verification.jsonl').open() as f:
            entries=list(map(json.loads,f))
        for j in entries:
            if j['event']!='search':
                continue
            local=[s for s in entries if s['attempt']==j['attempt']]
            votes=[s for s in local if s['event']=='compare']
            names=('launch','search','compare','decision','recovery')
            def first(event):
                return next((round(k['stamp']-j['anchor_stamp'],4) for k in local if k['event']==event),None)
            print('   attempt',j['attempt'],'search_s',round(j['elapsed'],4),
                  'tasks/proposals/retained',len(j['jobs']),len(j['proposals']),len(j['candidates']),
                  'anchor to',','.join(names),[first(e) for e in names],len(votes),'comparisons')
            require(all(k['winner_without_far']==-1 for k in votes),'control without observations decided')
    return scores


if __name__=='__main__':
    old,new=[analyze(Path(s).resolve()) for s in sys.argv[1:]]
    require(old['reference_sha256']==new['reference_sha256'] and old['maps']['B']==new['maps']['B'],
            'changed reference or base trajectory')
