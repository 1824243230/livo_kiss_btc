"""Read the already exported C5 observability diagnostics from the outbound-only map."""
from pathlib import Path
import csv,collections,math,yaml
work=Path(__file__).resolve().parent
old=work.parents[1]/'runs/main/mapping/C5/mapping'
config=yaml.safe_load((old/'offline_summary.yaml').read_text())
m=collections.defaultdict(lambda:collections.defaultdict(list))
for r in csv.DictReader((old/'observability.csv').open()):
    if float(r['measured'])>=config['weak_threshold']:continue
    m[int(r['round'])][int(r['begin_ns']),int(r['end_ns'])].append(tuple(float(r[k]) for k in ('measured','proposed','accepted')))
for key,a in m.items():
    iteration=config['iterations'][key-1]
    assert len(a)==iteration['joint_windows']
    spans=[(right-left)*1e-9 for left,right in a]
    print('round',key,'windows',len(a),'duration min/max s',min(spans),max(spans),
          'can span >4s gap',sum(x>4. for x in spans),'merged',iteration['cross_window_accepted'],'longest',iteration['max_span_s'])
    spectral=[v[0] for w in a.values() for v in w]
    print('eigenvalue min',min(spectral),'null count',sum(x<=float(config['null_threshold']) for x in spectral))
    for c,mode in [(1,'full'),(2,'accepted')]:
        vals=[math.sqrt(sum(row[c]**2 for row in v)) for v in a.values()]
        print(mode,'aggregate weak norm min/max',min(vals),max(vals),'at limit or over',sum(x>=config['weak_limit']-1e-7 for x in vals))
