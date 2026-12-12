"""Run outbound-only ablations with only the instrumented offline library mounted."""
import concurrent.futures, pathlib, os, sys
work=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(work.parents[1]/'hawkins_v2'))
import run_degenerate as base
os.environ.update(base.dc.old.THREADS)
binary=work/sys.argv[1]/'liboffline_mapping_core.so'
assert binary.is_file(),binary
def run(label):
    root=base.new_run(work/'variants'/label)
    group=root/'mapping/C5'
    group.mkdir(parents=True)
    base.save(group/'profile.json',dict(variant='C5'))
    target=group/'mapping'
    base.save(root/'control.json',dict(normal_switch=label,instrumented_core=base.digest(binary),
          solver=base.digest(base.OFFLINE),instrumented_source=base.digest(binary.with_name('diagnostic.cpp')),
          original_source=base.digest(binary.with_name('baseline.cpp')),threads=base.dc.old.THREADS))
    cmd=base.isolated(group)+['--ro-bind',binary,base.LIB/'liboffline_mapping_core.so','--setenv','NORMAL_STUDY',label,base.OFFLINE]
    if base.invoke(group/'solve.log',cmd+['--manifest',base.MANIFEST,'--output',target,'--profile',group/'profile.json'])!=0:
        print('FAILED',label,flush=True)
        return
    assert base.invoke(group/'verify.log',cmd+['--verify',target])==0
    doc=base.read_mapping(root,'C5')
    base.seal(root)
    print('complete', label, [(r['normal_effective_observations'],r['cross_window_accepted']) for r in doc['iterations']],doc['holdout'],flush=True)
(work/'variants').mkdir(exist_ok=True)
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
    list(pool.map(run,sys.argv[2:]))
