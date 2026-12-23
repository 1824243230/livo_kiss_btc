"""Generate a PRIVATE diagnostic build from the unchanged production offline code."""
import pathlib,subprocess,shlex,hashlib,sys,shutil,tarfile
work=pathlib.Path(__file__).resolve().parent
root=work.parents[2]
# before.tar preserves the original source paths.
archive_member='src/yh_livo/src/offline_factors.cpp'
flags=root/'build/yh_livo/CMakeFiles/offline_mapping_core.dir'
path=work/sys.argv[1]
path.mkdir()
with tarfile.open(work.parent/"before.tar") as archive:
    f=archive.extractfile(archive_member).read().decode()
assert hashlib.sha256(f.encode()).hexdigest()=="dcf26a2d0c4cca38e20f1945b6be6580f694b7136c18b8440cdf2a79e27db125"
(path/'baseline.cpp').write_text(f)
def alter(a,b):
    global f
    assert f.count(a)==1,(a,f.count(a))
    f=f.replace(a,b)
alter('constexpr double normalSigma=.039;', '''constexpr double normalSigma=.039;
const std::string variantSwitch=std::getenv("NORMAL_STUDY")?std::getenv("NORMAL_STUDY"):"all";
const bool varianceEnabled=variantSwitch.find("noVariance")==std::string::npos;
const bool groupEnabled=variantSwitch.find("noGroup")==std::string::npos;
const bool joint=variantSwitch.find("joint")!=std::string::npos;
const bool noCross=variantSwitch.find("noCross")!=std::string::npos;''')
alter('const double variance=f->observation->normal_variance;', 'const double variance=varianceEnabled?f->observation->normal_variance:0.;')
alter('f->weight=1./group.size();','f->weight=groupEnabled?1./group.size():1.;')
alter('if(variant=="C5") connectSurfaces','if(!noCross && variant=="C5") connectSurfaces')
alter('if(normals && !guarded)','if(normals && (!guarded || joint))')
alter('if(guarded) {\n        // Average', 'if(guarded && joint) angularScale[m.index].push_back(factor.sigma/normalSigma);\n      if(guarded && !joint) {\n        // Average')
if len(sys.argv)>2:
    exec((work/sys.argv[2]).read_text())
(path/'diagnostic.cpp').write_text(f)
for file in flags.glob('src/offline/*.o'):
    if file.name!='offline_factors.cpp.o': shutil.copy(file,path/file.name)
params=next(shlex.split(l.split(' = ',1)[1]) for l in (flags/'flags.make').read_text().splitlines() if l.startswith('CXX_INCLUDES = '))
subprocess.run(['/usr/bin/g++-9','-O3','-DNDEBUG','-fPIC','-std=c++17',*params,'-c','diagnostic.cpp','-o','offline_factors.cpp.o'],cwd=path,check=True)
link=(flags/'link.txt').read_text().replace(str(root/'devel/lib/liboffline_mapping_core.so'),'./liboffline_mapping_core.so').replace('CMakeFiles/offline_mapping_core.dir/src/offline/','')
subprocess.run(shlex.split(link),cwd=path,check=True)
print(hashlib.sha256((path/'liboffline_mapping_core.so').read_bytes()).hexdigest())
