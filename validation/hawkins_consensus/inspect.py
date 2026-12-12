"""Read operational evidence only, including partially flushed trials."""
from collections import Counter
from pathlib import Path
from statistics import median
import json, sys
root=Path(sys.argv[1]) / 'localization/C5/L6/localization'
for f in sorted(root.glob('*/verification.jsonl')):
    with f.open() as fd:
        r=[json.loads(line) for line in fd if line.endswith('\n')]
    print(f.parent.name,Counter(a['event'] for a in r))
    for a in r:
        if a['event'] not in ('launch','search','decision','cancel','final','handoff','recovery'):continue
        print(' ',a['attempt'],a['event'],round(a['stamp']-a['anchor_stamp'],2),a['reason'][:90])
    for attempt in sorted({a['attempt'] for a in r}):
        b=[a for a in r if a['event']=='compare' and a['attempt']==attempt]
        if not b:continue
        print('  ',attempt,len(b), 'scans, winners', Counter(a['winner'] for a in b),'control', Counter(a['winner_without_far'] for a in b))
        h=b[-1]['hypotheses']
        if not h: continue
        scores=[]
        for i in range(len(h)):
            v=[a['hypotheses'][i] for a in b if len(a['hypotheses'])>i]
            scores.append((sum(j['support']-j['conflict'] for j in v),i,max(j.get('strong_scans',0) for j in v),sum(j.get('reverse_excluded',False) for j in v),max(j.get('excluded_places',0) for j in v),max(j.get('scans',0) for j in v)))
        print('   net, idx, strong, reverse frames, excluded /',len(h)-1,', confirmed')
        print('   ',sorted(scores,reverse=True)[:3], 'first',scores[0])
