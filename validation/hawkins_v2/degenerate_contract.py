"""Input and protocol boundaries for Hawkins. Do not import any scoring code here."""
import hashlib
import copy
import json
from pathlib import Path

import run_comparison as old
from run_comparison import HERE, ROOT, digest, read, require

CHANGE = 'improve-degenerate-mapping-and-global-relocalization'
LOCK = ROOT/'openspec/changes'/CHANGE/'baseline.sha256'
if not LOCK.is_file():
    archived = list((ROOT/'openspec/changes/archive').glob('*-'+CHANGE+'/baseline.sha256'))
    if len(archived) == 1:
        LOCK = archived[0]
BASE = ROOT/'validation/hawkins_p0_20261212_1446'
POST = ROOT/'validation/hawkins_p1_20261212_postreview'
LOCK_HASH = '7a12e28767a3ea64075dadf209fbca58d8d8bfe34f772b6a4aecfcea54739099'


def locks(path):
    path = Path(path).absolute()
    require(path == path.resolve() == LOCK, 'unregistered lock or alias')
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == LOCK_HASH, 'changed baseline lock')
    result = dict(line.split('  ', 1)[::-1] for line in raw.decode().splitlines())
    require(len(result) == 29, 'baseline incomplete')
    return result


def fresh(out):
    path = Path(out).absolute()
    require(path.resolve() == path and not path.exists(), 'output exists or is aliased')
    for base in (BASE, POST, HERE, ROOT/'bag'):
        require(base not in path.parents, 'output inside protected data')
    require(not any((parent/name).exists() for parent in path.parents for name in ('seal.json','plan.json')),
            'cannot nest runs inside a sealed or active batch')
    return old.new_run(path)


def check_source(spec, verify_contents=True):
    # Check paths before opening any caller-provided files.
    paths = dict(bag=HERE/'input/outbound.bag', camera=HERE/'camera.yaml',
                 mask=HERE/'input/valid_mask.png', sensor=BASE/'B/sensor.yaml',
                 trajectory=BASE/'B/mapping/raw_trajectory.tum',
                 observations=BASE/'B/mapping/observations.csv')
    allowed = locks(LOCK)
    manifest = BASE/'C/manifest.json'
    require(manifest == manifest.resolve() and
            digest(manifest) == allowed[str(manifest.relative_to(ROOT))], 'invalid source manifest')
    require(spec == read(manifest) and spec['stop_ns'] == old.TURN and
            spec['calibration_id'] == old.RIG, 'untrusted outbound manifest')
    for name, path in paths.items():
        require(path.resolve() == path and spec[name] == str(path), 'source alias '+name)
        if verify_contents:
            require(digest(path) == spec['sha256'][name], 'source changed '+name)
    return spec


def baseline(lock):
    expected = locks(lock)
    old.lock_inputs(ROOT, expected)
    for base in (BASE, POST):
        old.check_seal(base)
    old.check_slices(HERE, read(HERE/'plans.json'))
    check_source(read(BASE/'C/manifest.json'), verify_contents=False)
    return expected

VARIANTS = ('C0','C1','C1f','C2','C3v','C3n','C4','C5')
FLAGS = ('multi_hypothesis_en','full_scan_quality_en','async_verify_en',
         'direction_check_en','cross_view_en')
HOLDOUT = 'b090c1b183ee5cf235434b7397895dd2661da692f82c37fc3cc4c7645639274c'


def plan():
    modes = {'L'+str(i):dict(zip(FLAGS, map(bool, bits))) for i, bits in enumerate([
        (0,0,0,0,0), (0,1,0,0,0), (1,0,0,0,0), (1,1,0,0,0),
        (1,1,1,0,0), (1,1,1,1,0), (1,1,1,1,1)])}
    return dict(protocol='hawkins-degenerate-v1', lock=LOCK_HASH, split_ns=old.TURN,
                starts=copy.deepcopy(old.TRIALS), variants=list(VARIANTS), new_map='C5', modes=modes,
                parallel=1, threads=dict(old.THREADS), rate=1, seed=0, holdout_sha256=HOLDOUT,
                profiles={v:dict(variant=v) for v in VARIANTS if v!='C0'},
                mapping=dict(frozen=['C1f','C2','C3v','C3n'],iterations=2,frozen_iterations=1,
                             walk_gyro=.00004,walk_acc=.003,imu_gap_s=.03,
                             null_threshold=1e-8,weak_threshold=1.,weak_limit=.5,
                             window=8,stride=4,min_holdout=.05,max_holdout_rmse_m=.5),
                localization=dict(max_direction_trials=4096,cell_m=1.,sector_deg=5,
                                  evidence_pitch_m=.25,bands_m=[20,40,150],tolerance_m=[.25,.65],
                                  min_support=6,min_support_ratio=.75,min_sectors=3,
                                  opposite_conflicts=6,opposite_max_ratio=.4,margin=.25,
                                  static_span_m=4,visual_inliers=18,visual_grid=6,visual_frames=2,
                                  final_scans=2,running=1,pending=1,expiry_s=.5),
                gates=dict(start_s=30, continuous_s=5, max_gap_s=.5, translation_m=.5,
                           rotation_deg=5, tail_s=5, stage_m=1., research_m=.2,
                           research_p95_m=.30, research_p95_deg=2.),
                trials=[[label,mode,name] for label,ms in [('C',modes),('C5',['L0','L6'])]
                        for mode in ms for name in old.TRIALS])


def validate_plan(record):
    require(json.dumps(plan(),sort_keys=True) == json.dumps(record,sort_keys=True), 'protocol drift')

PREFIX = '/laserMapping/localization/'


def assignments(c5_available):
    return [dict(map=label, mode=mode, name=name,
                 unavailable='C5_not_frozen' if label=='C5' and not c5_available else None)
            for label,mode,name in plan()['trials']]


def profile(mode, assets):
    settings = old.localization_config(POST/'D_base')
    options = settings['localization']
    flags = plan()['modes'][mode]
    options.update(flags)
    options.update(map_index_path=assets['index'],evidence_path='',evidence_sha256='')
    if flags['direction_check_en']:
        options.update(evidence_path=assets['evidence'],evidence_sha256=assets['sha256']['evidence'])
    return settings


def validate_parameters(params, observed, mode, name, assets, trial):
    import json
    canonical = lambda data: json.dumps(data,sort_keys=True,allow_nan=False)
    require(canonical(params)==canonical(observed), 'actual parameters differ')
    expected = profile(mode,assets)['localization']
    expected.update(map_path=assets['prior'],metadata_path=assets['prior']+'.yaml',enabled=True,
                    motion_query=old.TRIALS[name][2],calibration_id=old.RIG)
    for key,value in expected.items():
        require(canonical(params[PREFIX+key])==canonical(value),'incorrect '+key)
    require(params['/laserMapping/evaluation/output_dir']==str(trial) and
            params['/laserMapping/evo/seq_name']=='hawkins_'+name and
            params['/laserMapping/evaluation/save_relocalization_queries'] is True and
            params['/laserMapping/loop_closure/enabled'] is False and params['/use_sim_time'] is True
            and not params.get('/laserMapping/sa_vio/local_quality_en') and not params.get('/laserMapping/saif/observability_en')
            and not params.get('/laserMapping/common/direct_bag_path'), 'invalid trial mode')
    ignore = ('map_index_path','evidence_path','evidence_sha256',*FLAGS)
    return {k:v for k,v in old.parameter_signature(params).items() if k not in {PREFIX+i for i in ignore}}


def assets_for(root, label):
    from ncd_common import map_identity
    require(label in ('C','C5'), 'unexpected map')
    folder = BASE/'C/mapping' if label=='C' else root/'mapping/C5/mapping'
    bundle = root/'localization'/label/'assets'
    prior = folder/'optimized_map.pcd'
    files = dict(prior=prior,metadata=Path(str(prior)+'.yaml'),
                 trajectory=folder/'optimized_trajectory.tum',summary=folder/'offline_summary.yaml',
                 index=bundle/'outbound.idx',evidence=bundle/'outbound.rays')
    require(all(f.resolve()==f and f.is_file() for f in files.values()), 'missing/aliased asset')
    hashes = {k:digest(f) for k,f in files.items()}
    if label=='C':
        require(hashes['index']==digest(POST/'outbound.idx'),'v1 index changed')
    return dict(map=label,identity=map_identity(prior,old.RIG),sha256=hashes,
                **{k:str(f) for k,f in files.items()})


def validate_pair(folder, name, binding):
    import yaml
    root = folder.parents[2]
    label,mode = folder.parent.name,folder.name
    require(folder==folder.resolve() and [label,mode,name] in plan()['trials'] and
            folder==root/'localization'/label/mode,'trial is outside protocol')
    assets = assets_for(root,label)
    settings = folder/'profile.yaml'
    require(binding == dict(mode=mode,assets=assets,profile_sha256=digest(settings),starts=old.TRIALS) and
            yaml.safe_load(settings.read_text())==profile(mode,assets),'wrong paired binding')
    return assets,folder/'localization'/name,settings
