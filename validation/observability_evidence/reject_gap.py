#!/usr/bin/python3
"""Copy a valid manifest to a negative fixture. Keep TUM/CSV aligned but omit one internal event."""
import json
import subprocess
import sys
from pathlib import Path
sys.path.insert(0,'validation/hawkins_v2')
from run_comparison import check_seal, digest, new_run, read, save

base=Path(sys.argv[1]).absolute()
check_seal(base)
fixture=new_run(Path(sys.argv[2]).absolute())
manifest=read(base/'C/manifest.json')
rows=read(base/'results.json')['maps']['B']['times']
i=len(rows)//2
for name,header in [('observations',1),('trajectory',0)]:
    before=Path(manifest[name])
    lines=before.read_text().splitlines(keepends=True)
    assert len(lines)==len(rows)+header
    skipped=lines.pop(i+header)
    if header:
        missing=skipped.split(',')[1]
    f=fixture/before.name
    f.write_text(''.join(lines))
    manifest[name]=str(f)
    manifest['sha256'][name]=digest(f)
save(fixture/'manifest.json',manifest)
cmd=['devel/lib/yh_livo/offline_mapping','--manifest',str(fixture/'manifest.json'),
     '--output',str(fixture/'mapping')]
run=subprocess.run(cmd,capture_output=True,text=True)
print(run.stderr,flush=True)
assert run.returncode==1 and 'uncommitted internal image interval at '+missing in run.stderr
assert not (fixture/'mapping').exists()
check_seal(base)
print('PASS internal image gap refused before solving or exporting. Original batch still sealed.')
