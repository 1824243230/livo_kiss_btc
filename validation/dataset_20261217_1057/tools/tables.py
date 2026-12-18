#!/usr/bin/python3
"""Refresh the report tables from the exact unrounded results."""
import csv,json
from pathlib import Path
root=Path(__file__).resolve().parents[1]
out=root/'analysis'
names={'recommended':'原推荐','native':'NCD 原生','directional':'方向融合','robust':'增强'}
groups={'hilti':'Hilti exp18','easy_cam0':'Quad-Easy · cam0','medium_cam0':'Quad-Medium · cam0',
        'easy_cam3':'Quad-Easy · cam3','medium_cam3':'Quad-Medium · cam3'}
def read(path):
    return json.loads(path.read_text())
def row(*cols):
    return '| '+' | '.join(str(v) for v in cols)+' |'
def table(keys):
    return [row(*keys),row('---','---',*(['---:']*(len(keys)-2)))]
main=table(['数据','配置','全程位置 cm','全程姿态 °','1 秒相对位置 cm','1 秒相对姿态 °','次圈位置 cm','次圈姿态 °'])
runtime=table(['数据','配置','入图 / 输出','保护激活记录','直接恢复','最长未入图 s','视觉质量为零','前端 P50 / P99 ms'])
audit=table(['数据','相机输入','激光输入','IMU 输入','初始化','空激光切片','无事件尾帧','输出位姿','真值使用 / 总数','1 秒样本对'])
ablation=table(['数据','对照组','位置变化 cm','姿态变化 °','1 秒相对位置变化 cm','次圈位置变化 cm'])
values=[]
for group,label in groups.items():
    d=out/group
    if not (d/'robust/metrics.json').exists():continue
    stats={}
    for mode,name in names.items():
        path=d/mode/'metrics.json'
        if not path.exists(): continue
        m=stats[mode]=read(path)
        def num(key):
            return f'{m[key]:.3f}' if key in m else '—'
        main.append(row(label,name,*[num(key) for key in ['rmse_pos_cm','rmse_rot_deg','rpe1s_rmse_pos_cm',
                                                         'rpe1s_rmse_rot_deg','lap2_rmse_pos_cm','lap2_rmse_rot_deg']]))
        runtime.append(row(label,name,f"{m['admitted']} / {m['poses']}",m['guard_active_rows'],m['explicit_recoveries'],
                           num('longest_pause_s'),m['q_zero'],f"{m['frontend_p50_ms']:.2f} / {m['frontend_p99_ms']:.2f}"))
    current=stats['robust']
    assert len({m['slices_sha256'] for m in stats.values()})==1
    info=read(d/'robust/input_audit.json')
    receipts=info['mapper']
    reasons=info['initialization_and_rejections']
    audit.append(row(label,receipts['camera']['count'],receipts['lidar']['count'],receipts['imu']['count'],
                     reasons.get('initializing',0),reasons.get('empty_lidar',0),len(info['verified_unsolved_tail_ns']),
                     current['poses'],f"{current['gt_used']} / {current['gt_total']}",current['rpe_pairs']))
    for mode,m in stats.items():
        if mode=='robust':continue
        deltas={'group':group,'reference':mode,'candidate':'robust'}
        for key in ['rmse_pos_cm','rmse_rot_deg','rpe1s_rmse_pos_cm','rpe1s_rmse_rot_deg','lap2_rmse_pos_cm','lap2_rmse_rot_deg']:
            if key in current:
                deltas[key+'_delta']=current[key]-m[key]
                deltas[key+'_pct']=100*(current[key]/m[key]-1)
        values.append(deltas)
        ablation.append(row(label,names[mode],*[f'{deltas[k]:+.4f}' if k in deltas else '—' for k in
                            ['rmse_pos_cm_delta','rmse_rot_deg_delta','rpe1s_rmse_pos_cm_delta','lap2_rmse_pos_cm_delta']]))
with (out/'changes.csv').open('w',newline='') as f:
    dw=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in values for k in r)))
    dw.writeheader()
    dw.writerows(values)
doc=(root/'tools/report_notes.md').read_text()
for k,v in [('accuracy',main),('input',audit),('runtime',runtime),('changes',ablation)]:
    doc=doc.replace('{{'+k+'}}','\n'.join(v))
(root/'README.md').write_text(doc)
