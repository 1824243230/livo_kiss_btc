#!/usr/bin/python3
"""Independently check stored rows, numeric aggregates and offline report coverage."""
import csv
import json
import re
from pathlib import Path
import numpy as np

root=Path(__file__).resolve().parents[1]
out=root/'analysis'
read=lambda p:json.loads(p.read_text())
report=(root/'report.html').read_text()
html_values=json.loads(re.search(r'const all=(.*);\n',report).group(1))
summary=read(out/'summary.json')
groups={'hilti','easy_cam0','easy_cam3','medium_cam0','medium_cam3'}
assert set(html_values)==groups and len(summary)==14
assert len(list(csv.DictReader((out/'summary.csv').open())))==len(summary)
for group in sorted(groups):
    g=out/group
    modes=html_values[group]['modes']
    assert set(modes)==({'recommended','robust'} if group=='hilti' else {'native','directional','robust'})
    assert (g/'comparison.png').read_bytes().startswith(b'\x89PNG')
    stamps=None
    for mode,series in modes.items():
        folder=g/mode
        run=root/'runs'/group/mode
        m=read(folder/'metrics.json')
        assert m==series['m'] and m in summary
        inp=read(folder/'input_audit.json')
        assert inp['camera_event_hash_verified'] and inp['native_input']
        assert sum(inp['initialization_and_rejections'].values())+len(inp['verified_unsolved_tail_ns'])+m['poses']==m['camera_count']
        assert m['poses']==sum(1 for _ in (run/'raw_trajectory.tum').open())
        assert m['gt_used']==len(series['values']) and m['gt_total']==m['gt_used']+len(list(csv.DictReader((g/'excluded_gt.csv').open())))
        errors=np.genfromtxt(folder/'errors.csv',delimiter=',',names=True,dtype=None,encoding='utf-8')
        if stamps is None:
            stamps=errors['stamp_ns']
        assert np.array_equal(errors['stamp_ns'],stamps)
        xyz=np.stack([errors['gt_'+k]-errors['est_'+k] for k in 'xyz'])
        np.testing.assert_allclose(np.sqrt((xyz**2).sum(0))*100,errors['pos_cm'],atol=1e-9)
        T=np.array(read(folder/'alignment.json'))
        assert abs(np.linalg.det(T[:3,:3])-1)<1e-9
        for prefix,file in [('', 'errors.csv'),('rpe1s_','rpe1s.csv')]+([] if group=='hilti' else [('lap2_','lap2_errors.csv')]):
            vals=np.genfromtxt(folder/file,delimiter=',',names=True,dtype=None,encoding='utf-8')
            if prefix=='rpe1s_':
                assert len(vals)==m['rpe_pairs'] and np.max(abs(vals['to_ns']-vals['from_ns']-10**9))<=50000000
            for key in ['pos_cm','rot_deg']:
                assert np.isfinite(vals[key]).all()
                rms=np.linalg.norm(vals[key])/np.sqrt(len(vals))
                assert abs(rms-m[prefix+'rmse_'+key])<1e-9
        print(group,mode,'OK',len(stamps),'GT poses',m['rpe_pairs'],'relative pairs')
print('All 14 runs verified.')
