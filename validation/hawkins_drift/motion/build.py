from pathlib import Path
import sys, shlex, subprocess
base=Path('build/yh_livo/CMakeFiles/relocalization_lifecycle_test.dir')
path=Path(__file__).resolve().parent
flags=[f for l in (base/'flags.make').read_text().splitlines() if l.startswith('CXX_') for f in shlex.split(l.split('=',1)[1])]
link=shlex.split((base/'link.txt').read_text())
for arg in sys.argv[1:]:
    if arg.endswith('.cpp'):
        subprocess.run(['g++-9',*flags,'-Isrc/yh_livo/tests','-O1','-c',arg,'-o',str(path/(Path(arg).stem+'.o'))],check=True)
    else:
        a=arg.split('+')
        subprocess.run(['g++-9',*[str(path/(x+'.o')) for x in a[1:]],'-o',str(path/a[0]),*link[link.index('-o')+2:]],check=True)
