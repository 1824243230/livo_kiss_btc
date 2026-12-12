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
ax=axes([.065,.58,.443,.23],'01    轨迹与漏检位置（俯视，单位为米）')
ax.plot(*xyz[:,:2].T,color=blue,lw=1.6,label='建图估计')
ax.plot(*ref[:,:2].T,color=green,lw=1.2,label='参考轨迹')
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
ax.text(.02,.92,'回环开关两组 RMSE 均为 %.3f m'%results['off']['translation_m']['rmse'],transform=ax.transAxes,va='top')
ax=axes([.653,.58,.292,.23],'03    漏检发生的阶段',axis='x')
stages=results['btc_replay']['true_revisits']['stages']
values=[stages.get(k,0) for k in ['coarse_votes','triangle_consensus','geometry_score','empty_descriptors']]
ax.barh(range(4),values,color=[rust,'#ed936e','#edb798','#f1cbb9'],height=.55)
for i,n in enumerate(values): ax.text(n+2,i,str(n),va='center',fontweight='bold')
ax.set(yticks=range(4),yticklabels=['粗匹配票数不足','三角形一致性不足','几何分数不足','无描述子'],xlim=(0,117),xlabel='未命中的查询子图数')
ax.invert_yaxis()
ax=axes([.653,.18,.292,.245],'04    1 倍速冷启动的前 40 秒',axis='x')
names=['return','static_0','motion_155','motion_205','motion_239']
colors={'WAIT_STATIONARY':'#a9bfd3','COLLECTING':'#a9bfd3','RELOCALIZING':blue,'VERIFYING':'#d69c2f','RECOVERING':'#d69c2f','TRACKING':green,'FAILED':rust}
for i,name in enumerate(names):
    r=results['localization'].get(name)
    if not r:continue
    changes=r['state_changes']
    for event,nxt in zip(changes,changes[1:]+[dict(seconds=r['metrics']['processed_duration_s'])]):
        left,right=event['seconds'],nxt['seconds']
        ax.barh(i,right-left,left=left,height=.56,color=colors.get(event['state'],'#ae88ce'))
ax.set(yticks=range(5),yticklabels=['回程 134 s','静止 189.81 s','运动 155 s','运动 205 s','运动 239 s'],xlim=(0,40),xticks=range(0,41,10),xlabel='自首个已处理雷达帧起（秒）')
ax.invert_yaxis()
legend={'等待或积累':'#a9bfd3','全图匹配':blue,'失败':rust}
if any(x['state'] in ('VERIFYING','RECOVERING') for r in results['localization'].values() for x in r['state_changes']):legend['验证或恢复']='#d69c2f'
if any(x['state']=='TRACKING' for r in results['localization'].values() for x in r['state_changes']):legend['跟踪']=green
ax.legend(handles=[Patch(facecolor=v,label=k) for k,v in legend.items()],frameon=False,loc='upper center',bbox_to_anchor=(.45,-.28),ncol=len(legend),fontsize=9)
fig.text(.06,.045,'建图轨迹按固定尺度 SE(3) 对齐。回程起点与静止起点覆盖同一段停留，分别展示，不重复计数。',color='#506780',fontsize=9)
fig.savefig(HERE/'overview.png',dpi=145)
