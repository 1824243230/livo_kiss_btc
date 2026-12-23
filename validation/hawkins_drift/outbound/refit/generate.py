from pathlib import Path
import difflib
work=Path(__file__).resolve().parent
root=work.parents[3]
source=root/'src/yh_livo/src/offline/offline_factors.cpp'
orig=source.read_text()
text=orig
s='      double value;\n      if(!graph.Evaluate({},&value'
assert orig.count(s)==1
text=text.replace(s,(work/'refresh.inc').read_text()+s).replace('#include <array>','#include <array>\n#include <iostream>')
patch=''.join(difflib.unified_diff(orig.splitlines(True),text.splitlines(True),'a/src/yh_livo/src/offline/offline_factors.cpp','b/src/yh_livo/src/offline/offline_factors.cpp'))
(work/'refit.patch').write_text(patch)
(work/'offline_factors.cpp').write_text(text.replace('options.num_threads=2;','options.num_threads=1;'))
