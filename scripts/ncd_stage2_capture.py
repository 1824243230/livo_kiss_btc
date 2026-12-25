"""Collect a fresh, isolated NCD replay with covariance and directional lidar observations."""
import argparse
from pathlib import Path
import subprocess

import yaml

import accuracy_ncd as accuracy
import evaluate_ncd as baseline
import ncd_common as c
import score_accuracy_ncd as score


def collect(study, dest, case, retrieval=None,factor=None,weighting=None):
    accuracy.read_protocol(study)
    folder, original = score.sensor_capture(study,case)
    if c.read_json(study/'scored/evidence.json')['files'][str(folder/'replay.json')] != c.sha(folder/'replay.json'):
        raise ValueError('changed original sensor receipt')
    params = dict(original['params'])
    bag = Path(params['/laserMapping/common/direct_bag_path'])
    if c.sha(bag)!=original['bag_sha256']:
        raise ValueError('changed source bag')
    params['/laserMapping/evaluation/output_dir'] = str(dest)
    params['/laserMapping/evaluation/record_constraint_support'] = True
    if retrieval:
        if case!="weighted":raise ValueError("loop proposals require the weighted mapping replay")
        params["/laserMapping/evaluation/loop_retrieval"]=retrieval
    if factor:
        if case!='weighted' or retrieval!='combined':raise ValueError('factorial requires combined mapping')
        params['/laserMapping/evaluation/independent_nearest']=factor in ('C','D')
        params['/laserMapping/evaluation/btc_consensus']=factor in ('B','D')
        params['/laserMapping/evaluation/weak_btc_budget']=2 if factor in ('B','D') else 0
    if weighting:
        if not factor:raise ValueError('weighting requires a frozen experiment')
        params['/laserMapping/evaluation/edge_weighting']=weighting
    c.new_dir(dest)
    with (dest/'launch.yaml').open('w') as f:
        yaml.safe_dump({k[len('/laserMapping/'):]:v for k,v in params.items() if k.startswith('/laserMapping/')},f)
    cmd = ['roslaunch','yh_livo','ncd_accuracy.launch','params:='+str(dest/'launch.yaml'),'output:='+str(dest)]
    effective = baseline.verified_params(cmd,params,set())
    artifacts = [accuracy.BIN/'fastlivo_mapping',accuracy.ROOT/'devel/lib/liblaser_mapping.so',
                 accuracy.ROOT/'devel/lib/liblio.so',accuracy.ROOT/'devel/lib/libloop_closure.so',
                 accuracy.ROOT/'devel/lib/libbtc_core.so',Path(__file__).resolve()]
    receipt = dict(sequence=original['sequence'],case=case,identity=original['identity'],
                   source=c.sha(folder/'replay.json'),bag_sha256=original['bag_sha256'],complete=False,
                   params=effective,command=cmd,software={str(p):c.sha(p) for p in artifacts})
    c.write_json(dest/'stage2_capture.json',receipt)
    with (dest/'launch.log').open('w') as f:
        subprocess.run(cmd,env=baseline.sensor_env(),stdout=f,stderr=subprocess.STDOUT,check=True)
    log=(dest/'launch.log').read_text(errors='replace')
    if '[ DIRECT BAG ] finished:' not in log or 'process has finished cleanly' not in log:
        raise RuntimeError('incomplete replay: '+str(dest))
    if not (dest/'constraint_observations.csv').is_file():
        raise RuntimeError('missing constraint observations')
    if case=='weighted':
        backend=c.read_json(dest/'backend_summary.json')
        if not backend['finished'] or backend['skipped_frames']:
            raise ValueError('incomplete backend roster')
        receipt['map']=c.map_identity(dest/'optimized_map.pcd',receipt['identity']['calibration'])
    receipt.update(complete=True,files={str(p.relative_to(dest)):c.sha(p) for p in dest.rglob('*')
                                      if p.is_file() and p.name!='stage2_capture.json'})
    c.write_json(dest/'stage2_capture.json',receipt)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--case',required=True,choices=('weighted','shift'))
    parser.add_argument('--retrieval',choices=('original','similarity_060','nearest','combined'))
    parser.add_argument('--factor',choices=list('ABCD'))
    parser.add_argument('--weighting',choices=['mask','directional','limited'])
    args=parser.parse_args()
    collect(args.study.resolve(),args.output.resolve(),args.case,args.retrieval,args.factor,args.weighting)
