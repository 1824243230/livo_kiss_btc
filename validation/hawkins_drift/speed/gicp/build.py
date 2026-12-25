from pathlib import Path
import sys,shlex,subprocess
d=Path(__file__).resolve().parent
for arg in sys.argv[1:]:
 base=Path('build/yh_livo/CMakeFiles/'+('localization' if 'kiss_relocalizer' in arg else 'ncd_search_trace_test')+'.dir')
 flags=[f for l in (base/'flags.make').read_text().splitlines() if l.startswith('CXX_') for f in shlex.split(l.split('=',1)[1])]
 if arg.endswith('.cpp'):
  cmd=['g++-9','-I'+str(d),'-Isrc/yh_livo/src/localization',*flags,'-fopenmp','-c',arg,'-o',str(d/(Path(arg).stem+'.o'))]
 else:
  link=shlex.split((base/'link.txt').read_text())
  cmd=['g++-9','-fopenmp',str(d/("ncd_search_trace_test.o" if arg=="unit" else "bench.o"))]
  if arg!='baseline':cmd.append(str(d/'kiss_relocalizer.o'))
  if arg!="baseline":cmd.append(str(d/"gravity_search.o"))
  cmd+=['-o',str(d/arg),*link[link.index('-o')+2:]]
  cmd=[str(d/'liblocalization.so') if x.endswith('liblocalization.so') else x for x in cmd]
  cmd+=['-lopencv_imgproc','-ltbb','.deps/install/lib/libsmall_gicp.so']
 print(arg,flush=True)
 subprocess.run(cmd,check=True)
