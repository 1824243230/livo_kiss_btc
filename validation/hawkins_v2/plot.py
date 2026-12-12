"""Generate the Hawkins figure from the GT, trajectory and scored state changes."""
from prepare import HERE
from score_loop import c, Reference, REFERENCE
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib import font_manager as fm
font=fm.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
mpl.rcParams.update({'font.family':font.get_name(),'font.size':10,'axes.unicode_minus':False,
    'text.color':'#162b42','axes.labelcolor':'#435d75','xtick.color':'#506780','ytick.color':'#506780',
    'axes.spines.right':False,'axes.spines.top':False,'axes.spines.left':False,
    'axes.spines.bottom':False,'xtick.major.size':0,'ytick.major.size':0})
truth=Reference(REFERENCE)
results=c.read_json(HERE/'results.json')
loop=results['loop']
queries=c.read_json(HERE/'full/loop_score/queries.json')['return_vs_outbound']
tr=c.read_tum(HERE/'full/mapping/optimized_trajectory.tum')
T=np.array(loop['trajectory']['optimized']['T_reference_map'])
xyz=(T@tr.poses)[:,:3,3]
ref=np.stack([truth.at(t)[:3,3] for t in tr.times])
dt=(tr.times-truth.times[0])/c.NS
err=np.linalg.norm(xyz-ref,axis=1)
fig=plt.figure(figsize=(13.4,8.5),facecolor='white')
fig.text(.06,.936,'Hawkins Long Corridor    /    回环与固定地图重定位',fontsize=20,weight='bold')
fig.text(.06,.898,'SA-LIVO     ·     VLP-16 + IMU + 10 Hz 相机     ·     回环使用全程数据，重定位只用去程地图',color='#506780',fontsize=11)
def axes(box,title,axis='both'):
    ax=fig.add_axes(box)
    ax.grid(axis=axis,color='#e6edf3',lw=.9); ax.set_axisbelow(True)
    ax.set_title(title,loc='left',fontweight='bold',pad=14,fontsize=13)
    return ax
blue='#235d9a'
green='#008477'
rust='#d15937'
ax=axes([.065,.58,.443,.23],'01    回环命中与漏检位置（米）')
ax.plot(*xyz[:,:2].T,color=blue,lw=1.6,label='建图估计')
ax.plot(*ref[:,:2].T,color=green,lw=1.2,label='参考轨迹')
hits=np.array([truth.at(q['stamp_ns'])[:2,3] for q in queries if q['outcome']=='H'])
if len(hits):
    ax.scatter(*hits.T,s=10,color=green,alpha=.8,label='命中',zorder=3)
missed=np.array([truth.at(q['stamp_ns'])[:2,3] for q in queries if q['outcome']=='M'])
if len(missed):
    ax.scatter(*missed.T,s=13,color=rust,alpha=.80,label='漏检子图',zorder=3)
ax.set_xlim(-10,255);ax.set_ylim(-9,78);ax.set_aspect('equal',adjustable='datalim')
ax.legend(frameon=False,loc='upper left',ncol=1,fontsize=9)
ax=axes([.065,.18,.443,.245],'02    建图位置误差（米）')
ax.fill_between(dt,err,color='#dcebf7')
ax.plot(dt,err,color=blue,lw=1.2)
ax.axvline(loop['reference']['split_from_start_s'],color='#607b95',lw=1.2,ls='--')
ax.text(136,4.25,'折返点',ha='left',color='#506780')
ax.set(xlim=(0,280),ylim=(0,4.8),xticks=range(0,281,40),xlabel='相对真值起点的时间（秒）')

ax.text(.02,.92,'关闭 %.3f m    开启 %.3f m  (RMSE)'%(results['off']['translation_m']['rmse'],loop['trajectory']['optimized']['translation_m']['rmse']),transform=ax.transAxes,va='top')
names=['static_0','motion_155','motion_205','motion_239']
labels=['静止 189.81 s','运动 155 s','运动 205 s','运动 239 s']
ax=axes([.638,.58,.305,.23],'03    定位平移误差 RMSE（米）',axis='x')
for k,offset,color,label in [('metrics',-.17,blue,'全局真值'),('local_metrics',.17,green,'同地去程锚点')]:
    for i,name in enumerate(names):
        v=results['localization'][name][k]['translation_m']
        if not v or v.get('rmse') is None:
            if k=='metrics':ax.text(.1,i,'无有效位姿',color=rust,va='center')
            continue
        err=v['rmse']
        ax.barh(i+offset,err,color=color,height=.29)
        ax.text(err+.045,i+offset,'%.2f'%err,va='center',color=color,fontsize=9)
ax.axvline(.5,ls='--',lw=.8,color=rust)
ax.set_xlim(0,ax.get_xlim()[1]*1.12)
ax.set(yticks=range(4),yticklabels=labels)
ax.invert_yaxis()
ax.legend(handles=[Patch(facecolor=blue,label='全局真值'),Patch(facecolor=green,label='同地去程锚点')],frameon=False,ncol=2,loc='upper center',bbox_to_anchor=(.48,-.09),fontsize=9)
ax=axes([.638,.18,.305,.245],'04    1 倍速冷启动状态',axis='x')
colors={'WAIT_STATIONARY':'#a9bfd3','COLLECTING':'#a9bfd3','RELOCALIZING':blue,'VERIFYING':'#d69c2f','RECOVERING':'#d69c2f','TRACKING':green,'FAILED':rust,'DEGRADED':rust}
for i,name in enumerate(names):
    r=results['localization'][name]
    changes=r['state_changes']
    for event,nxt in zip(changes,changes[1:]+[dict(seconds=r['metrics']['processed_duration_s'])]):
        left,right=event['seconds'],nxt['seconds']
        ax.barh(i,right-left,left=left,height=.56,color=colors.get(event['state'],rust))
ax.set(yticks=range(4),yticklabels=labels,xlim=(0,40),xticks=range(0,41,10),xlabel='自首个已处理雷达帧起（秒）')
ax.invert_yaxis()
legend={'等待或积累':'#a9bfd3','全图匹配':blue,'复核或恢复':'#d69c2f','跟踪':green,'降级或失败':rust}
ax.legend(handles=[Patch(facecolor=v,label=k) for k,v in legend.items()],frameon=False,loc='upper center',bbox_to_anchor=(.42,-.28),ncol=len(legend),fontsize=8)
r=loop['return_vs_outbound']
fig.text(.06,.045,'回环命中 %d / %d，误边 %d。局部误差仅用于分析地图形变。'%(r['H'],r['P'],r['wrong_edges']),color='#506780',fontsize=9)
fig.savefig(HERE/'overview.png',dpi=145)
