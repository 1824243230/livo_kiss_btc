"""Tabulate ordered per-image PnP checks, without changing any threshold."""
from pathlib import Path
import csv
import sys
from collections import defaultdict

bags=defaultdict(list)
for name in sys.argv[1:]:
    with Path(name).open() as f:
        for row in csv.DictReader(f):
            r={key:int(row[key]) for key in ('tracks','pairs','valid','cells','second_valid','second_cells','consistent')}
            passed=[r['tracks']>=18,r['pairs']>=18,r['valid']>=18,
                    r['valid']>=18 and r['cells']>=6,r['second_valid']>=18,
                    r['second_valid']>=18 and r['second_cells']>=6,bool(r['consistent'])]
            assert passed==sorted(passed,reverse=True)
            bags[row['bag']].append(passed)
print('| 片段 | 输入 | 地标 ≥18 | 互检 ≥18 | 初次内点 ≥18 | 初次网格 ≥6 | 二次内点 ≥18 | 二次网格 ≥6 | 两解一致 |')
print('| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |')
for name,rows in bags.items():
    print('|',name,'|',len(rows),'|',' | '.join(str(sum(c)) for c in zip(*rows)),'|')
