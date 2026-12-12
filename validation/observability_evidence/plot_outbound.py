#!/usr/bin/python3
"""Plot fixed, sealed alignments. Scoring only. Run from the workspace root."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,'validation/hawkins_v2')
from score_runs import Reference,REFERENCE,associated,c
from run_comparison import T0,check_seal,digest,read

root=Path(sys.argv[1]).absolute()
check_seal(root)
results=read(root/'results.json')
assert digest(REFERENCE)==results['reference_sha256']
truth=Reference(REFERENCE)
print("""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 980 510" role="img" aria-labelledby="title desc">
<title id="title">Hawkins 去程的平移与旋转误差</title>
<desc id="desc">A 为原始前端，B 为改进前端，C 为离线联合优化。采用每组已封存的去程刚体变换。</desc>
<rect width="980" height="510" rx="13" fill="#f8fafc"/>
<g font-family="Noto Sans CJK SC,Microsoft YaHei,sans-serif" font-size="14" fill="#243346">
<text x="40" y="35" font-size="19" font-weight="bold">去程误差随时间变化</text>""")
colors={'A':('#788593','原前端 A'),'B':('#00756b','改进前端 B'),'C':('#be4c14','离线联合 C')}
x=lambda t:75+t*6.5
for i,(g,(color,label)) in enumerate(colors.items()):
    left=485+i*150
    print(f'<path d="M{left} 30h24" stroke="{color}" stroke-width="3"/><text x="{left+32}" y="35">{label}</text>')
for low,high in [(5,65),(95,125)]:
    print(f'<rect x="{x(low)}" width="{x(high)-x(low)}" y="72" height="375" fill="#e9eff5"/>')
for start,scale,name in [(235,36,'平移误差 (m)'),(445,21,'旋转误差 (°)')]:
    print(f'<text x="20" y="{start-167}" font-weight="bold">{name}</text>')
    for v in (range(5) if start==235 else range(0,8,2)):
        row=start-scale*v
        print(f'<path d="M75 {row} H927" stroke="#ccd5df"/><text x="58" y="{row+5}" text-anchor="end">{v}</text>')
for t in [5,20,35,50,65,80,95,110,125]:
    print(f'<text x="{x(t)}" y="469" text-anchor="middle">{t}</text>')
print('<text x="496" y="497" text-anchor="middle">相对采集起点 (s)</text>')
for g,(color,label) in colors.items():
    _,stamps,est,ref=associated(root/g/'mapping/optimized_trajectory.tum',truth)
    fit=results['maps'][g]['fit']
    assert list(stamps)==results['maps'][g]['times']
    transform=np.asarray(fit['T_reference_map'])
    errors=np.array([c.errors(gt,transform@pt) for gt,pt in zip(ref,est)])
    for j,(start,scale,key) in enumerate([(235,36,'translation_m'),(445,21,'rotation_deg')]):
        assert abs(np.sqrt(np.mean(errors[:,j]**2))-fit[key]['rmse'])<1e-8
        pts=' '.join(f'{x((t-T0)*1e-9):.1f},{start-scale*v:.1f}' for t,v in zip(stamps,errors[:,j]))
        print(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="1.6" stroke-linejoin="round" opacity="0.9"><title>{label}</title></polyline>')
print('</g></svg>')
