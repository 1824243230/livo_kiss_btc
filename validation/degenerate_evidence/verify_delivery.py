"""Check the readable reports and the post-checkpoint build without rerunning sensors."""
import hashlib
import json
from pathlib import Path
import re
import struct
import sys
from xml.etree import ElementTree

from check_boundaries import check_collections

e = Path(__file__).resolve().parent
f = e/'final'
v = e.parent/'hawkins_v2'
root = Path(sys.argv[1]).resolve()
change_name = 'improve-degenerate-mapping-and-global-relocalization'
spec = Path('openspec/changes/archive')/('2026-12-13-'+change_name)
sha = lambda file: hashlib.sha256(file.read_bytes()).hexdigest()
checked = 0
for change in (f/'source-scope.log').read_text().splitlines():
    path = Path(change.split(' ',1)[1])
    assert path.is_file()
    if path.suffix=='.py':
        compile(path.read_text(),str(path),'exec')
    elif path.suffix=='.launch':
        ElementTree.parse(str(path))
    checked += 1
print('source files accounted for, Python syntax and launch XML PASS', checked)
report = v/'degenerate_report.md'
table = v/'degenerate_tables.md'
assert sha(root/'scoring/results.json') in report.read_text()
assert sha(root/'seal.json') in report.read_text()
links = 0
for path in [report,table]:
    for url in re.findall(r'\]\(([^)]+)\)',path.read_text()):
        assert (path.parent/url.split('#')[0]).exists(),url
        links+=1
    assert all(l.rstrip()==l for l in path.read_text().splitlines())
blob = (v/'degenerate_trials.png').read_bytes()
assert blob.startswith(b'\x89PNG') and struct.unpack('>II',blob[16:24])==(2085,930)
rows = [[c.strip() for c in t.split('|')[1:-1]] for t in table.read_text().splitlines() if t.startswith('| ')]
x = json.loads((root/'scoring/results.json').read_text())
manifest,matrix = check_collections(root,x)
slots = executed = 0
for label,groups in x['localization'].items():
    for mode,section in groups.items():
        summary=[row for row in rows if row[:2]==[label,mode] and len(row)==9]
        assert len(summary)==1 and summary[0][3]==f"{section['passed']}/{section['denominator']}"
        if label not in x['assets']:
            assert summary[0][4:]==['—','—','—','未运行','—']
        else:
            poses=sum(len(t['pose_errors']) for t in section['trials'].values())
            assert list(map(int,summary[0][4:7]))==[poses,section['wrong_count'],section['overflows']]
        for name,item in section['trials'].items():
            details = [row for row in rows if row[:3]==[label,mode,name]]
            slots+=1
            if item.get('unavailable'):
                assert details==[[label,mode,name,item['unavailable']]+['—']*11]
                continue
            assert len(details)==4,(label,mode,name,len(details))
            row,candidates,queue,timing = details
            assert row[3]==item['metrics']['verdict'] and row[4]==item['local_metrics']['verdict']
            assert int(row[9])==item['wrong_count']
            assert row[10]==format(item['longest_correct_s'],'.3f')
            assert row[12]==format(100*item['fixed_tail']['valid_fraction'],'.1f')+'%'
            assert int(candidates[3])==item['candidates']['launches']
            assert int(queue[4])==item['input_overflow']
            assert queue[8]==format(item['progress_lag_s']['max'],'.3f')
            executed+=1
assert slots==len(matrix['rows'])==36
assert executed==sum(row['unavailable'] is None for row in matrix['rows'])
print('report links, PNG size, table rows, run hashes PASS',links,executed,'of',slots)
status=[row for row in rows if len(row)==6 and row[1] in ('0','1')]
assert [row[0] for row in status]==list(manifest['groups'])
for row in status:
    label=row[0]
    item=manifest['groups'][label]
    assert row[1:3]==[str(item['solve_exit']),str(item.get('holdout_exit','—'))]
    if item['available']:
        assert row[3:]==['可评分','—','—']
    else:
        assert row[3]=='失败' and row[4].endswith(item['failure'].strip().splitlines()[-1].strip().replace('|','/'))
        stage='solve' if item['solve_exit'] else 'holdout'
        assert row[5]==f'[{stage}.log](../{root.name}/mapping/{label}/{stage}.log)'
        assert not any(r[:2]==[label,'1275'] for r in rows)
for label,result in x['maps'].items():
    matches=[row for row in rows if row[:2]==[label,'1275']]
    assert len(matches)==1 and matches[0][2]==format(result['fit']['translation_m']['rmse'],'.3f')
ctest = (f/'61-ctest.log').read_text()
py = (f/'61-python.log').read_text()
assert '100% tests passed, 0 tests failed out of 18' in ctest
assert 'Ran 35 tests' in py and py.strip().endswith('OK')
assert 'Ran 4 tests' in (f/'61-probe.log').read_text()
assert len((f/'61-lock.log').read_text().splitlines())==29
lines = [line for line in (f/'ledger.log').read_text().splitlines() if line.endswith(' PASS')]
assert len(lines)==26
for line in lines:
    name=line.split()[1]
    if name.startswith('test_'):
        assert re.search('^'+name+' .*? \\.\\.\\. ok',py,re.M),name
    else:
        assert '"id":"'+name+'","status":"PASS"' in ctest,name
assert not x['incomplete'] and x['exit'] in (0,1)
assert f"audit PASS, recorded score exit {x['exit']}" in (f/'system-audit.log').read_text().splitlines()
expected=f"interface checks PASS, actual performance_met {x['performance_met']} score exit {x['exit']}"
assert expected in (f/'boundaries.log').read_text().splitlines()
print(len(x['maps']),'map entries including B and C,',len(x['mapping']),'of',len(manifest['groups']),
      'variants scored, 29 locks, post-checkpoint tests, 26 mappings and independent audit PASS')
checkpoints = re.findall(r'\[系统审计\]\((.*?)\)',(spec/'tasks.md').read_text())
assert len(set(checkpoints))==len(checkpoints)==19
for path in checkpoints:
    assert (spec/path).is_file() and change_name in (spec/path).read_text()
print('checkpoint records PASS',len(checkpoints))
