from pathlib import Path
import shlex,sys,subprocess,shutil,hashlib
work=Path(__file__).resolve().parent
root=work.parents[3]
build=root/'build/yh_livo/CMakeFiles/offline_mapping_core.dir'
t=work/sys.argv[1]
t.mkdir()
params=next(shlex.split(l.split(' = ',1)[1]) for l in (build/'flags.make').read_text().splitlines() if l.startswith('CXX_INCLUDES = '))
def run(cmd):
    subprocess.run(cmd,cwd=t,check=True)
run(['/usr/bin/g++-9','-O1','-DNDEBUG','-std=c++17',*params,'-I'+str(root/'src/yh_livo/tests'),str(work/'gate_test.cpp'),
    '-lopencv_core','-lopencv_video','-lopencv_imgproc','-o','gate_test'])
run([t/'gate_test'])
for f in (build/'src/offline').glob('*.o'):
    if f.name!='offline_factors.cpp.o':shutil.copy(f,t/f.name)
run(['/usr/bin/g++-9','-O3','-DNDEBUG','-fPIC','-std=c++17',*params,'-c',str(work/'offline_factors.cpp'),'-o','offline_factors.cpp.o'])
link=(build/'link.txt').read_text().replace(str(root/'devel/lib/liboffline_mapping_core.so'),'./liboffline_mapping_core.so').replace('CMakeFiles/offline_mapping_core.dir/src/offline/','')
run(shlex.split(link))
print(hashlib.sha256((t/'liboffline_mapping_core.so').read_bytes()).hexdigest())
