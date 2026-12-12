"""Check necessary verification conditions on the best local candidate per attempt."""
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'hawkins_v2'))
from run_degenerate import check_seal, require


def inspect(root, rows):
    check_seal(root)
    for r in rows:
        if not r['local_best_index']:
            continue
        i = int(r['local_best_index'])
        d = root/'localization/C5/L6/localization'/r['start']
        stream = [j for j in map(json.loads, (d/'verification.jsonl').read_text().splitlines())
                  if j['attempt']==int(r['attempt'])]
        search, = [j for j in stream if j['event']=='search']
        votes = [j for j in stream if j['event']=='compare']
        require(len(votes)==int(r['comparison_count']), 'incomplete comparison')
        viable = opposite = unique = 0
        known = max_support = max_eliminated = max_scans = 0
        for record in votes:
            others = record['hypotheses'][:]
            live = others.pop(i)
            require(live['pose']==search['candidates'][i], 'candidate has changed')
            def ratio(item):
                return item['support']/max(1,item['support']+item['conflict'])
            def excluded(item):
                return item['conflict']>=6 and ratio(item)<=.40 and ratio(live)-ratio(item)>=.25
            max_support = max(max_support,live['support'])
            max_scans = max(max_scans,live['scans'])
            known += live['visual']!='unknown'
            if live['support']<6 or ratio(live)<.75 or live['sectors']<3 or live['visual']=='conflict':
                continue
            viable += 1
            if not excluded({k:live['opposite_'+k] for k in ['support','conflict']}):
                continue
            opposite += 1
            n = sum(excluded(h) and h['visual']!='support' for h in others)
            max_eliminated = max(n,max_eliminated)
            unique += n==len(others)
        yield dict(start=r['start'],attempt=r['attempt'],alternatives=len(search['candidates'])-1,
                   comparisons=len(votes), max_support=max_support, visual_known=known,
                   pass_counts_and_sectors=viable, exclude_reverse=opposite,
                   max_competitors_excluded=max_eliminated, exclude_all=unique, max_scans=max_scans)


if __name__=='__main__':
    batch=Path(sys.argv[1]).resolve()
    with Path(sys.argv[2]).open() as f:
        result=list(inspect(batch,csv.DictReader(f)))
    if result:
        output=csv.DictWriter(sys.stdout,fieldnames=list(result[0]))
        output.writeheader()
        output.writerows(result)
