#!/usr/bin/python3
"""Build a standalone, offline report from the scored runs. No web assets are used."""
import csv
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
groups={}
for name in ['hilti','easy_cam0','medium_cam0','easy_cam3','medium_cam3']:
    folder=root/'analysis'/name
    modes={}
    for mode in ['recommended','native','directional','robust']:
        score=folder/mode/'metrics.json'
        if not score.is_file():
            continue
        with (folder/mode/'errors.csv').open() as f:
            samples=list(csv.DictReader(f))
        if not modes:
            ts=[r['stamp_ns'] for r in samples]
            ref=[[round(float(r[k]),5) for k in ['t_s','gt_x','gt_y']] for r in samples]
        assert ts==[r['stamp_ns'] for r in samples]
        modes[mode]=dict(m=json.loads(score.read_text()),values=[
            [round(float(r[k]),5) for k in ['est_x','est_y','pos_cm','rot_deg']] for r in samples])
    if modes:
        groups[name]=dict(modes=modes,reference=ref)
page=(root/'tools'/'report_template.html').read_text()
(root/'report.html').write_text(page.replace('__EXPERIMENTS__',json.dumps(groups,separators=(',',':'),allow_nan=False)))
