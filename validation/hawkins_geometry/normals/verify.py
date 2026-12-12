"""Verify source, fit steps, hold-out identities and private build records."""
from pathlib import Path
import sys
import yaml

work=Path(__file__).resolve().parent
sys.path.insert(0,str(work.parents[1]/'hawkins_v2'))
import run_degenerate as base
import run_refined as focused

labels={'controls':'all noCross noGroup noVariance noGroup_noVariance noGroup_noVariance_joint',
        'bounds':'balanced bundle balanced_pair bundle_pair',
        'region':'bundleRegion bundleRegion_strong'}
source=None
success=failed=zero=0
for family, cases in labels.items():
    for label in cases.split():
        root=work/'variants'/label
        group=root/'mapping/C5'
        commands=base.read(group/'solve.command.json')
        record=base.read(root/'control.json')
        assert record['normal_switch']==label
        build=work/family
        assert record['instrumented_source']==base.digest(build/'diagnostic.cpp')
        assert record['instrumented_core']==base.digest(build/'liboffline_mapping_core.so')
        assert record['original_source']==base.digest(build/'baseline.cpp')
        assert commands['argv'][commands['argv'].index('NORMAL_STUDY')+1]==label
        if label=='bundleRegion_strong':
            assert commands['exit']==1 and 'NO_CONVERGENCE' in base.solver_failure(group,label)
            failed+=1
            continue
        assert commands['exit']==0 and base.read(group/'verify.command.json')['exit']==0
        base.check_seal(root)
        doc=base.read_mapping(root,'C5')
        if source is None:
            source=doc
        assert doc['input_sha256']==source['input_sha256']
        assert doc['holdout']['sha256']==source['holdout']['sha256']
        assert doc['iterations'][0]['plane_observations']==source['iterations'][0]['plane_observations']
        if label!='noCross':
            assert doc['iterations'][0]['association_sha256']==source['iterations'][0]['association_sha256']
        if label=='bundle':
            best=doc
        zero+=sum(step['accepted_step']==0 for step in doc['iterations'])
        success+=1

assert success==11 and failed==1 and zero==0
print('diagnostics checked',success,'failed solver correctly recorded',failed,'zero accepted steps',zero)
release=work/'production-check'
base.check_seal(release/'mapping')
prod=focused.checked_map(release)
assert prod['input_sha256']==source['input_sha256']
assert prod['holdout']['sha256']==source['holdout']['sha256']
assert prod['iterations'][0]['association_sha256']==source['iterations'][0]['association_sha256']
for index,step in enumerate(prod['iterations']):
    before,after=step['initial_cost_imu_plane_vision'],step['final_cost_imu_plane_vision']
    assert all(x<=y+1e-7 for x,y in zip(after[1:],before[1:]))
    assert sum(after)<=sum(before)+1.e-7
    assert step['accepted_step']==best['iterations'][index]['accepted_step']>0
    print('round',index+1,'step',step['accepted_step'],'geometry_rejected_steps',step['geometry_rejected_steps'])
    print('  initial',before,'final',after)
print('production zero accepted steps',sum(step['accepted_step']==0 for step in prod['iterations']))
print('diagnostic transfer', best['holdout']['covered'],prod['holdout']['covered'],best['holdout']['rmse_m'],prod['holdout']['rmse_m'])
