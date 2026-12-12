from pathlib import Path
import os,sys
d=Path(__file__).resolve().parent
sys.path.insert(0,str(d.parents[2]/'hawkins_v2'))
import run_degenerate as r
os.environ.update({k:"1" for k in r.dc.old.THREADS})
root=r.new_run(d/sys.argv[1])
binary=d/sys.argv[2]/'liboffline_mapping_core.so'
group=root/'mapping/C5'
group.mkdir(parents=True)
r.save(group/'profile.json',dict(variant='C5'))
r.save(root/'lib.json',dict(sha256=r.digest(binary)))
args=r.isolated(group)+['--ro-bind',binary,r.LIB/'liboffline_mapping_core.so',r.OFFLINE]
assert r.invoke(group/'solve.log',args+['--manifest',r.MANIFEST,'--output',group/'mapping','--profile',group/'profile.json'])==0
assert r.invoke(group/'verify.log',args+['--verify',group/'mapping'])==0
doc=r.read_mapping(root,'C5')
r.seal(root)
print(doc['holdout'])
for row in doc['iterations']:
 print({k:row[k] for k in ['accepted_step','initial_cost_imu_plane_vision','final_cost_imu_plane_vision','cross_window_accepted']})
