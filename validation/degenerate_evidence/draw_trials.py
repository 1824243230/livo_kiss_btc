"""Plot the sealed progress and globally scored poses. No truth file or changing settings."""
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Rectangle

from check_boundaries import MODES, STARTS, check_collections

run = Path(sys.argv[1]).resolve()
results = json.loads((run/'scoring/results.json').read_text())
_,matrix = check_collections(run,results)
data = results['localization']
total = len(matrix['rows'])
executed = sum(r['unavailable'] is None for r in matrix['rows'])
published = correct = 0
fig = plt.figure(figsize=(13.9,6.2), dpi=150,facecolor='white')
ax = fig.add_axes([0,0,1,1])
ax.set_xlim(0,1390)
ax.set_ylim(620,0)
ax.set_axis_off()
ink = '#162c42'
slate = '#50627a'
palette = {'等待或收集':'#e4eaf1','搜索、复核或恢复':'#8fb4d3','降级或失锁':'#da8c16',
           '已发布且超限':'#c8433b','已发布且合格':'#008472'}
regular = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
def txt(x,y,text,size=10,color=ink,bold=False,align='left'):
    font = FontProperties(fname=regular.replace('Regular','Bold') if bold else regular)
    ax.text(x,y,text,ha=align,va='center',fontproperties=font,fontsize=size,color=color)
def rect(x,y,w,h,color):
    ax.add_patch(Rectangle((x,y),w,h,color=color,linewidth=0))
txt(30,35,f'Hawkins   /   冷启动状态与全局误差（已执行 {executed}/{total} 次）',16,bold=True)
txt(1355,37,'每行一组配置，横轴为相对输入起点的秒数',10,slate,align='right')
for x,(label,color) in zip([30,203,426,590,782],palette.items()):
    rect(x,70,22,12,color)
    txt(x+31,76,label,10,slate)
txt(1355,76,'竖虚线标出末 5 秒',10,slate,align='right')
rows=[(label,mode) for label,modes in MODES.items() for mode in modes]
labels=['原定位','仅整圈','原多假设','多假设与整圈','加异步','加方向与远场','加跨视角']
trials=list(STARTS)
titles=['静止起点   189.80595 s','运动起点   155 s','运动起点   205 s','运动起点   239 s']
rect(20,511,1348,42,'#eef5f9')
width = 262
txt(30,131,'图  /  模式',10,slate,True)
for i,(m,mode) in enumerate(rows):
    y = 171+i*42+(14 if i>=7 else 0)
    txt(30,y+11,m+'  /  '+mode,10,ink,True)
    txt(116,y+11,labels[int(mode[1])],10,slate,i==8)
for col,(name,title) in enumerate(zip(trials,titles)):
    x0=226+col*291
    txt(x0+width/2,118,title,10.5,ink,True,'center')
    for i,(m,mode) in enumerate(rows):
        y=171+i*42+(14 if i>=7 else 0)
        path=run/'localization'/m/mode/'localization'/name
        d=data[m][mode]['trials'][name]
        if d.get('unavailable'):
            txt(x0+width/2,y+11,'C5 未冻结，未运行',9.4,slate,align='center')
            continue
        start=d['fixed_tail']['end_ns']-40000000000
        valid={r['ns']:r['translation_m']<=.5 and r['rotation_deg']<=5 for r in d['pose_errors']}
        assert len(valid)==len(d['pose_errors'])
        assert d['wrong_count']==sum(not ok for ok in valid.values())
        published+=len(valid)
        correct+=sum(valid.values())
        states=[r for r in map(json.loads,(path/'events.jsonl').open()) if r['kind']=='progress']
        intervals=[]
        for j,r in enumerate(states):
            t=r['ns']
            stop=min(start+40000000000,t+500000000,states[j+1]['ns'] if j+1<len(states) else start+40000000000)
            if t in valid:
                label='已发布且合格' if valid[t] else '已发布且超限'
            elif r['state'] in ('LOST','DEGRADED'):
                label='降级或失锁'
            elif r['state'] in ('RELOCALIZING','VERIFYING','RECOVERING'):
                label='搜索、复核或恢复'
            else:
                label='等待或收集'
            if intervals and intervals[-1][1]==t and intervals[-1][2]==label:
                intervals[-1][1]=stop
            else:
                intervals.append([t,stop,label])
        for t,stop,label in intervals:
            rect(x0+width*(t-start)/4e10,y,width*(stop-t)/4e10,23,palette[label])
    for tick in range(0,41,10):
        x=x0+width*tick/40
        txt(x,147,str(tick),9,slate,align='center')
        ax.plot([x,x],[159,540],color='#63778c',lw=.4,alpha=.28)
    ax.plot([x0+width*.875]*2,[159,540],color=ink,lw=.7,alpha=.85,dashes=[2.5,3])
txt(30,569,'C 为旧图，C5 为预先指定的新图。底色突出正式组合 C5 / L6。颜色按处理时刻绘制，每条记录最多延伸 0.5 秒，空白表示无进度覆盖。',9.4,slate)
txt(30,595,f'单帧合格要求全局平移误差 ≤ 0.5 m 且旋转误差 ≤ 5°。已执行的试次共发布 {published:,} 帧，其中 {correct:,} 帧合格，{published-correct:,} 帧超限。',9.4,ink)
fig.savefig(run.parent/'hawkins_v2'/'degenerate_trials.png',dpi=150)
