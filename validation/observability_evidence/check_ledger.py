#!/usr/bin/python3
"""Check the 29 registered behaviors against tests, task assertions and review evidence."""
import re,sys,pathlib,collections
R=pathlib.Path(sys.argv[1])
p,t,d=[(R/x).read_text() for x in ['proposal.md','tasks.md','design.md']]
caps=set(re.findall('^- `([a-z-]+)` ',p,re.M))
specs=sorted((R/'specs').glob('*/spec.md'))
assert caps=={x.parent.name for x in specs},caps
reqs=[]; ss=[]
for f in specs:
 for line in f.read_text().splitlines():
  if line.startswith('### Requirement: '):
   req=line.split(': ',1)[1];reqs.append(req)
  if line.startswith('#### Scenario: '):ss.append((req,line.split(': ',1)[1]))
assert len({s for r,s in ss})==len(ss)
ledger=[tuple(x.strip(' `') for x in l.split('|')[1:-1]) for l in p.splitlines() if l.endswith('🟢 |')]
assert sorted(ss)==sorted((r,s) for r,s,*etc in ledger)
assert set(reqs)==set(r for r,*etc in ledger)
tasks={}; hours=0
for part in re.split(r'(?m)^- \[x\] ',t)[1:]:
 n=part.split()[0]
 assert n not in tasks
 fields=dict(re.findall(r'^  - (.+?)：(.+)$',part,re.M))
 assert '验证' in fields and '风险' in fields and '依赖' in fields and '分系统影响' in fields
 hours+=int(fields['估时'].split()[0])
 assert fields['依赖']=='无' or fields['依赖'] in tasks
 tasks[n]=(fields['覆盖 scenario'].split(' / '),fields['文件'])
assert collections.Counter((n,s) for n,(names,files) in tasks.items() for s in names)==collections.Counter((n,s) for r,s,f,z,n,a in ledger)
for r,s,f,z,n,a in ledger:
 assert pathlib.Path(f).is_file() and f in tasks[n][1] and z and len(z)>4,(n,f,z)
assert len(set(z for r,s,f,z,n,a in ledger))==len(ledger)
ev=pathlib.Path('validation/observability_evidence')
cp=(ev/'post_review_ctest.log').read_text()
py=(ev/'post_checks.log').read_text()
for r,s,f,z,n,a in ledger:
 assert z in pathlib.Path(f).read_text(),(f,z)
 if f.endswith('.cpp'): assert cp.count('"id":"'+z+'","status":"PASS"')==1,z
 else: assert re.search('^'+re.escape(z)+r' .*\.\.\. ok$',py,re.M),z
 print(f'PASS {n} {s} -> {f} {z}')
assert all((ev/(tag+'.exit')).read_text().strip()=='0' for tag in ('post_review_ctest','post_review_build','post_checks','p0_audit','p1_audit','post_p1_audit','post_boundaries','review_handoffs','rejected_gap'))
assert not re.search(r'^- \[ \]',t,re.M)
assert '🔴 |' not in p
assert hours==57
for field in ['整体性能预期变化','影响哪些分系统','这是局部优化还是全局协调','如果是局部优化，对全局失调的风险','完整形状与裁剪记录','预期行为模型','与既有架构/风格的遵循关系','caller impact 分析','change-scope: scope-large']:
 assert field in p
for doc in [d,t,p]:
 for link in re.findall(r'\]\(([^)]+)\)',doc):
  assert (R/link.split('#')[0]).exists(),link
print(f'PASS {len(specs)} capabilities, {len(reqs)} requirements, {len(ss)} scenarios, {len(tasks)} tasks, {len(ledger)} mappings, {len(set(row[2] for row in ledger))} existing test files. {hours} h. All cases passed with registered evidence.')
