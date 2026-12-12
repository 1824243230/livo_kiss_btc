"""Summarize shared outbound holdout identities and optimization diagnostics."""
from pathlib import Path
import sys,math,yaml,csv,statistics,hashlib
work=Path(__file__).resolve().parent
def read(label):
    folder=work/'variants'/label/'mapping/C5/mapping'
    if label.startswith('@'):
        folder=Path(label[1:])
    doc=yaml.safe_load((folder/'offline_summary.yaml').read_text())
    assert doc['holdout']['training_overlap']==0 and doc['holdout']['identity_valid']
    for name in ['holdout.csv','keyframes.csv','observability.csv']:
        assert hashlib.sha256((folder/name).read_bytes()).hexdigest()==doc['sha256'][name]
    with (folder/'holdout.csv').open() as f:
        held={(row['scan_header_ns'],row['index']):float(row['residual_m'])
              for row in csv.DictReader(f) if row['residual_m']}
    assert len(held)==doc['holdout']['covered']
    with (folder/'keyframes.csv').open() as f:
        keys=[(float(row['delta_m']),math.degrees(float(row['delta_rad']))) for row in csv.DictReader(f)]
    return doc,held,keys
def rms(vals):
    return math.sqrt(statistics.fmean(x*x for x in vals))
def show(label):
    doc,held,keys=read(label)
    assert controls['input_sha256']==doc['input_sha256']
    assert controls['holdout']['sha256']==doc['holdout']['sha256']
    if 'noCross' not in label:
        assert controls['iterations'][0]['association_sha256']==doc['iterations'][0]['association_sha256']
    pair=sorted(shared.keys() & held.keys())
    a,b=doc['iterations']
    print(label, len(held),round(rms(held.values()),6),round(doc['holdout']['p95_m'],6),len(pair),
        round(rms(shared[k] for k in pair),6),round(rms(held[k] for k in pair),6),
        a['accepted_step'],b['accepted_step'],b['trusted_keyframes'],b['cross_window_accepted'],
        round(rms(x for x,y in keys),4),round(rms(y for x,y in keys),4),
        *[round(x,2) for x in b['final_cost_imu_plane_vision']])
controls,shared,_=read('all')
print('label support rmse_m p95_m paired_support paired_baseline_m paired_test_m step1 step2 trusted2 cross2 key_rms_delta_m key_rms_delta_deg final_imu final_plane final_visual')
for label in sys.argv[1:]:
    show(label)
