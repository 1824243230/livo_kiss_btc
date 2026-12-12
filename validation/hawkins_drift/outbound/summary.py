"""Readonly checks of fixed outbound holdouts, no localization or ground truth inputs."""
from pathlib import Path
import csv,sys,yaml,math,json,hashlib
root=Path(__file__).resolve().parent
prev=root.parents[1]/'hawkins_consensus/runs/confirmed'
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def values(path):
    folder=path/'mapping/C5/mapping'
    doc=yaml.safe_load((folder/'offline_summary.yaml').read_text())
    assert sha(folder/'offline_summary.yaml')==(folder/'offline_summary.sha256').read_text().strip()
    assert doc['sha256']['holdout.csv']==sha(folder/'holdout.csv')
    with (folder/'holdout.csv').open() as f:
        e={(row['scan_header_ns'],row['index']):float(row['residual_m']) for row in csv.DictReader(f) if row['residual_m']}
    assert len(e)==doc['holdout']['covered']
    return doc,e

old,baseline=values(prev)
print('variant covered rmse p95 common previous_rmse new_rmse accepted_step cross_window_accepted')
libraries={'base':'tilt.so','sparse':'sparse.so','robust':'robust.so'}
for name in list(libraries)+sys.argv[1:]:
    path=root/name if name in libraries else Path(name).resolve()
    if name in libraries:
        assert json.loads((path/'lib.json').read_text())['sha256']==sha(root/libraries[name])
        for rel,expected in json.loads((path/'seal.json').read_text()).items():
            assert sha(path/rel)==expected,rel
        group=path/'mapping/C5'
        for operation in ('solve','verify-retry' if name=='base' else 'verify'):
            assert json.loads((group/(operation+'.command.json')).read_text())['exit']==0
    doc,e=values(path)
    assert old['input_sha256']==doc['input_sha256']
    h=doc['holdout']
    assert h['sha256']==old['holdout']['sha256'] and h['training_overlap']==0
    common=set(e)&set(baseline)
    def rms(m):return math.sqrt(sum(m[key]**2 for key in sorted(common))/len(common))
    print(name,h['covered'],h['rmse_m'],h['p95_m'],len(common),rms(baseline),rms(e),
          [row['accepted_step'] for row in doc['iterations']],[row['cross_window_accepted'] for row in doc['iterations']])
