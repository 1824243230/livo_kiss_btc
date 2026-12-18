from pathlib import Path
import shlex,sys,subprocess,hashlib
work=Path(__file__).resolve().parent
root=work.parents[3]
sys.path.insert(0,str(work.parents[2]/'hawkins_v2'))
import run_degenerate as r
build=root/'build/sa_livo/CMakeFiles/offline_mapping_core.dir'
params=next(shlex.split(l.split(' = ',1)[1]) for l in (build/'flags.make').read_text().splitlines() if l.startswith('CXX_INCLUDES = '))
out=r.new_run(work/sys.argv[1])
r.save(out/'profile.json',dict(variant='C5'))
exe=out/'inspect'
subprocess.run(['/usr/bin/g++-9','-O3','-DNDEBUG','-std=c++17',*params,'-I'+str(root/'src/sa_livo/src/offline'),str(work/'inspect.cpp'),'-L'+str(root/'devel/lib'), '-loffline_mapping_core','-lopencv_core','-lopencv_imgproc','-lopencv_video','-o',str(exe)],check=True)
files=[exe,work/'inspect.cpp',root/'src/sa_livo/src/offline/offline_association.cpp',root/'devel/lib/liboffline_mapping_core.so']
r.save(out/'manifest.json',{str(f):r.digest(f) for f in files})
cmd=r.isolated(out)+[exe,r.MANIFEST,out/'profile.json',out]
assert r.invoke(out/'inspect.log',cmd)==0
r.seal(out)
