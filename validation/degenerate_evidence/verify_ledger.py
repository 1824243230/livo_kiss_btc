from pathlib import Path
import collections,sys,re,subprocess

def current_path(path):
 # Archived references predate the module directories. Require a unique match
 # under the original src/ or tools/ tree, even for duplicate basenames.
 path=Path(path)
 # Resolve paths recorded before the package rename without rewriting the ledger.
 if path.parts[:2] == ('src', 'sa_livo'):
  path = Path('src/yh_livo', *path.parts[2:])
 if path.suffix in ('.cpp','.h') and path.parent.parts[-3:] in (
     ('src','yh_livo','src'), ('src','yh_livo','tools')) and not path.exists():
  matches=list(path.parent.glob('*/'+path.name))
  assert len(matches)==1,(path,matches)
  return matches[0]
 return path

r=Path('openspec/changes/archive/2026-12-13-improve-degenerate-mapping-and-global-relocalization')
old=Path('openspec/changes/archive/2026-12-13-improve-observability-and-offline-mapping')
e=Path('validation/degenerate_evidence/final')
pending='--pending' in sys.argv
logs={f.stem:f.read_text(errors='replace') for f in e.glob('*_test.log')}
assert len(logs)==7
for target, log in logs.items():
 assert '100% tests passed, 0 tests failed out of 1' in log and 'exit=0' in log, target
assert '100% tests passed, 0 tests failed out of 18' in (e/'ctest.log').read_text()
py=(e/'python.log').read_text()
assert 'Ran 35 tests' in py and py.rstrip().endswith('OK') and 'skipped' not in py
assert 'Ran 4 tests' in (e/'online.log').read_text()
assert len((e/'lock.log').read_text().splitlines())==29
p,t,d=[(r/n).read_text() for n in ["proposal.md","tasks.md","design.md"]]
caps=set(re.findall(r'^- `([a-z-]+)` ',p,re.M)); specs=sorted(r.glob('specs/*/spec.md'))
assert caps=={f.parent.name for f in specs}
req=[];sc=[]
for f in specs:
 # The previous delta stays immutable. The current delta must now be
 # present once in the main spec, including every registered scenario.
 prior=(old/'specs'/f.parent.name/'spec.md').read_text()
 synced=(Path('openspec/specs')/f.parent.name/'spec.md').read_text()
 for block in f.read_text().split('### Requirement: ')[1:]:
  name=block.splitlines()[0];req.append(name);assert '### Requirement: '+name+'\n' not in prior
  heading='### Requirement: '+name+'\n'
  assert synced.count(heading)==1 and '### Requirement: '+block.strip() in synced, (f,name)
  assert ' SHALL ' in block
  for s in block.split('#### Scenario: ')[1:]:
   assert '- **WHEN**' in s and '- **THEN**' in s
   sc.append((name,s.splitlines()[0]))
assert len(sc)==len(set(s[1] for s in sc))
rows=[tuple(x.strip(' `') for x in l.split('|')[1:-1]) for l in p.splitlines() if l.endswith(('🟢 |','🔴 |'))]
assert set(sc)==set((q,s) for q,s,*_ in rows)
assert set(req)==set(x[0] for x in rows)
assert len(rows)==len(set(x[3] for x in rows))
tasks={}; hours=0;prev='无'
cmake=Path('src/yh_livo/cmake/Tests.cmake').read_text()
assert t.count('- [x] ')==(18 if pending else 19)
for part in re.split(r'(?m)^- \[[x ]\] ',t)[1:]:
 n=part.split()[0];assert n not in tasks
 fields=dict(re.findall(r'^  - (.+?)：(.+)$',part,re.M));assert set(fields)=={'文件','风险','验证','分系统影响','依赖','估时','覆盖 scenario'}
 assert fields['依赖']==prev
 prev=n
 hours+=int(fields['估时'].split()[0]);tasks[n]=(fields['覆盖 scenario'].split(' / '),fields['文件'])
 for path in re.findall(r'`([^\x60]*)`',fields['文件']):
  assert current_path(path).is_file() or Path(path).name in ['run_degenerate.py','degenerate_contract.py','score_degenerate.py'],path
 if fields['验证'].startswith('`T '):
  for test in fields['验证'].split('`')[1].split()[1:]:
   assert 'add_test(NAME '+test+' ' in cmake,test
assert ' → '.join(tasks) in t and str(hours)+' 工时' in t and str(round(hours*.35,1))+' 工时' in t
assert collections.Counter((n,s) for n,(names,_) in tasks.items() for s in names)==collections.Counter((n,s) for _,s,f,z,n,a in rows)
for _,s,f,z,n,a in rows:
 assert Path(f).is_file() and f in tasks[n][1] and z in Path(f).read_text(),(s,z)
 assert a==('🔴' if pending and n=='5.1' else '🟢')
 if f.endswith('.py'):
  assert re.search('^'+z+' .*? \\.\\.\\. ok',py,re.M),z
 else:
  target='loop_pipeline_test' if f.endswith('.h') else Path(f).stem
  pattern='"id":"'+z+'","status":"PASS"'
  assert pattern in logs[target] and pattern in (e/'ctest.log').read_text(),z
 print(n,z,'PASS')
links=0
for doc in r.rglob('*.md'):
 data=doc.read_text()
 for link in re.findall(r'\]\(([^)]+)\)',data):
  dest=current_path(doc.parent/link.split('#')[0]);assert dest.exists(),(doc,link)
  if '#L' in link: assert len(dest.read_bytes().splitlines())>=int(link.split('#L')[-1])
  links+=1
 assert all(line==line.rstrip() for line in data.splitlines())
 assert not any(x in data for x in ['TODO','todo.md','TBD','<!--','§','@REPORT@'])
for script in re.findall(r'```bash\n([\s\S]*?)```',t):
 subprocess.run(['bash','-n'],input=script,text=True,check=True)
print('Validated',len(caps),'capabilities',len(req),'requirements',len(sc),'scenarios',len(rows),'mappings',len(tasks),'tasks',hours,'h',links,'link targets, test files, CTest registrations, shell syntax and unique deltas.')
