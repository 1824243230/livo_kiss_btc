"""Replay the recorded static query without a motion cancellation. No tracking or verification."""
from pathlib import Path
from prepare import HERE, ROOT, read
import json, subprocess
from score_loop import c

trial=HERE/'localization/static_0'
query,=(trial/'queries').glob('*.yaml')
meta=read(query)
original=c.read_json(trial/'params.json')
params={k.rsplit('/',1)[1]:v for k,v in original.items() if k.startswith('/laserMapping/localization/')}
identity=c.map_identity(params['map_path'],params['calibration_id'],c.read_json(trial/'request.json')['map'])
plan=dict(map=params['map_path'],parameters=params,calibration_id=params['calibration_id'],strategy='original',
    queries=[dict(offset_s=meta['anchor_stamp']-c.read_json(HERE/'starts.json')['gt_origin_ns']/c.NS,
                  cloud=str(query.with_suffix('.pcd')),gravity=meta['gravity'],verification=[])])
folder=HERE/'static_search'
folder.mkdir(exist_ok=True)
c.write_json(folder/'plan.json',plan)
subprocess.run([ROOT/'devel/lib/yh_livo/ncd_motion_match',folder/'plan.json',folder/'trace.yaml'],check=True)
row,=read(folder/'trace.yaml')
result={k:row.get(k) for k in ['search_seconds','complete','search_reason','hypotheses','map_preparation_seconds']}
result['scope']='Offline traced blind search only. Radius/voxel filtering reapplied by the diagnostic tool. No independent verification or tracking.'
result['query_sha256']=c.sha(query.with_suffix('.pcd'))
c.write_json(folder/'result.json',result)
print(result)
