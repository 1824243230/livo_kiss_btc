from pathlib import Path
import sys,shlex,subprocess
base=Path('build/sa_livo/CMakeFiles/ncd_search_trace_test.dir')
f=Path('validation/hawkins_geometry/recall/bin')
def flags():
 for l in (base/'flags.make').read_text().splitlines():
  if l.startswith('CXX_'):
   yield from shlex.split(l.split('=',1)[1])
for arg in sys.argv[1:]:
 if arg.endswith('.cpp'):
  path=Path(arg)
  cmd=['g++-9',*flags(),'-fopenmp','-I','src/sa_livo/tests','-fno-access-control','-O2','-c',str(path),'-o',str(f/(path.stem+'.o'))]
 else:
  original=shlex.split((base/'link.txt').read_text())
  cmd=['g++-9','-fopenmp',str(f/'ncd_search_trace_test.o')]
  if arg!='before':cmd.append(str(f/'gravity_search.o'))
  cmd.extend(['-o',str(f/arg),*original[original.index('-o')+2:]])
  cmd=[str(f/'before.so') if x.endswith('liblocalization.so') else x for x in cmd]
  cmd+=['-lopencv_imgproc']
 print(arg,flush=True)
 subprocess.run(cmd,check=True)
