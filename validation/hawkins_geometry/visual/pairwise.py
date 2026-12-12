"""Read-only paired descriptor and pose counts on the same acquisition."""
import csv
from pathlib import Path
import sys

def parse(path):
    with Path(path).open() as rows:
        return {(r['bag'], int(r['header_ns'])):r for r in csv.DictReader(rows)}

def report(name,pairs):
    def transitions(pass_test):
        return tuple(sum((pass_test(old),pass_test(new))==want for old,new in pairs)
                     for want in ((True,True),(True,False),(False,True),(False,False)))
    print(name,'rows',len(pairs),'both / old only / new only / neither')
    for label,fn in [('reciprocal',lambda r:int(r['pairs'])>=18),
                     ('valid inliers',lambda r:int(r['valid'])>=18),
                     ('PnP',lambda r:r['consistent']=='1')]:
        print(label,*transitions(fn))
    for i,label in enumerate(('old','new')):
        nums=[int(p[i]['valid']) for p in pairs]
        print(label,'max positive-depth RANSAC inliers',max(nums),'over 5',sum(n>5 for n in nums))
        if name=='outbound_nonkey':
            checked=[p[i] for p in pairs if p[i]['consistent']=='1']
            print(label,'vs frozen poses',len(checked),'disagreements',
                  sum(float(r['outbound_camera_position_delta_m'])>.5 or
                      float(r['outbound_camera_rotation_delta_deg'])>5 for r in checked))

base=Path('validation/hawkins_refine/visual')
current=Path(__file__).parent
for part in ('outbound','return'):
    old=parse(base/('final-'+part+'.csv'))
    new=parse(current/(sys.argv[1]+'-'+part+'.csv'))
    selected=[(old[k],new[k]) for k in old if k[0]!='outbound']
    assert all(k in old for k in new if k[0]!='outbound')
    assert len(selected)==(949 if part=='outbound' else 1600)
    report('outbound_nonkey' if part=='outbound' else 'return',selected)
