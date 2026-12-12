"""Print paired results without reading reference poses or modifying sealed files."""
from collections import Counter
import json
from pathlib import Path
import sys

from check_boundaries import check_collections

RUN = Path(sys.argv[1]).resolve()
DOC = Path(__file__).resolve().parents[1]/'hawkins_v2'
data = json.loads((RUN/'scoring/results.json').read_text())
manifest,matrix = check_collections(RUN,data)
maps = data['maps']
loc = data['localization']
lines = []
out = lines.append

def tab(head,rows):
    out('\n| '+' | '.join(head)+' |')
    out('|'+'|'.join(['---']*len(head))+'|')
    for row in rows:
        assert len(row)==len(head)
        out('| '+' | '.join(str(x).replace('|','/').replace('\n',' ') for x in row)+' |')
    out('')

def f(x,n=3):
    return '—' if x is None else f'{x:.{n}f}'

def pct(x):
    return f'{100*x:.1f}%'

def mark(x):
    return '达标' if x else '未达标'

def ratio(x):
    return '是' if x else '否'

def fmt_first(d):
    return '—' if not d else ' / '.join(f(d[k],2) for k in ('seconds','translation_m','rotation_deg'))

def resources(file):
    seconds,kb=map(float,file.read_text().splitlines()[-1].split())
    return f'{seconds:.1f} / {kb/1024:.0f}'

def mode_desc(key):
    return ['原搜索','仅整圈','原多假设','原多假设与整圈','增加异步','增加方向与远场','增加跨视角'][int(key[1])]

def summarise(row):
    if row.get('unavailable'):
        return row['unavailable']
    attempts=row['candidates']['prefix']
    if not attempts:
        failures=[(v,k) for k,v in row['status_reasons'].items() if k]
        return max(failures)[1] if failures else '未启动搜索'
    reasons=Counter(a['reason'] or a.get('search_reason','') for a in attempts)
    return '，'.join(f'{k} ×{v}' for k,v in reasons.most_common(2))

def trials():
    for label, groups in loc.items():
        for mode, section in groups.items():
            for name,t in section['trials'].items():
                yield label,mode,name,t

def prefix(t):
    return [r for a in t['candidates']['prefix'] for r in a.get('comparisons',[])]

def controls():
    out('# Hawkins Long Corridor 配对实测明细\n')
    out(f"批次 [{RUN.name}](../{RUN.name}/plan.json)。[机器评分](../{RUN.name}/scoring/results.json)与[各阶段退出记录](../degenerate_evidence/{RUN.name}/status.log)。以下统计保留失败与拒发。数值在展示时取整，判定使用原值。")
    out('\n## 去程地图\n')
    out('C 为已冻结的旧图。C0 在新批次重求。C1 使用统一惯性处理，C4 增加联合弱方向约束，C5 再启用跨窗联系。固定关联对照 C1f、C2、C3v、C3n 分别为对照、恒偏置、移除视觉、移除法向旋转残差。C1f 与 C1 同时有初值和关联策略的差异。')
    groups=manifest['groups']
    out(f"\n预登记建图 {len(groups)} 组，可评分 {len(data['mapping'])} 组。建图退出码 {manifest['exit']}，整批评分退出码 {data['exit']}。失败组保留在下表，误差与留出统计只包含可评分地图。")
    status=[]
    for k,item in groups.items():
        reason=log='—'
        if not item['available']:
            parts=item['failure'].strip().splitlines()
            reason=parts[0] if len(parts)==1 else parts[0].rstrip()+' … '+parts[-1].strip()
            stage='solve' if item['solve_exit'] else 'holdout'
            log=f"[{stage}.log](../{RUN.name}/mapping/{k}/{stage}.log)"
        status.append([k,item['solve_exit'],item.get('holdout_exit','—'),
                       '可评分' if item['available'] else '失败',reason,log])
    tab(['建图组','求解退出码','C0 留出退出码','状态','失败摘要','失败日志'],status)
    a=[]
    for k,m in maps.items():
        fit=m['fit']
        rr=m['rpe_s']
        result=data['comparison'].get(k,{})
        a.append([k,fit['samples'],f(fit['translation_m']['rmse']),f(fit['translation_m']['p95']),
                  f(fit['rotation_deg']['p95']),*[f(rr[str(s)][d]['rmse']) for s in (5,30) for d in ('translation_m','rotation_deg')],
                  ' / '.join(f(v) for v in fit['endpoint_relative_error_m_deg']),
                  ratio(result['improved']) if result else '基准'])
    tab(['组','帧','ATE RMSE m','平移 P95 m','旋转 P95 °','5 s m','5 s °','30 s m','30 s °','首尾 m / °','综合改善'],a)
    out('5 s 与 30 s 列均为相对 RMSE。所有地图分别用去程进行一次固定尺度刚体对齐。两项平移统计须同时改善，旋转 P95、30 s 两项 RMSE 和首尾两项误差均不得变差。')
    b=[]
    for k,m in data['mapping'].items():
        check=m['holdout']
        it=m['iterations'][-1]
        b.append([k,check['points'],check['covered'],pct(check['covered']/check['points']),
                  check['training_overlap'],f(check['rmse_m'],4),f(check['p95_m'],4),
                  it['plane_observations'],it.get('plane_normal_observations','—'),it['visual_observations'],
                  it.get('joint_windows','—'),it.get('cross_window_accepted','—'),it.get('cross_window_rejected','—'),
                  f(it.get('max_span_s'),2),resources(RUN/'mapping'/k/'solve.resources')])
    tab(['组','留出','有支撑','覆盖','与训练重叠','RMSE m','P95 m','平面','法向','视觉','窗口','跨窗接受','拒绝','跨度 s','求解 s / MiB'],b)
    out('各列使用末轮计数。资源为外层进程的实耗秒与最大驻留集，C0 的额外留出校验单独计时。— 表示旧格式无此项。留出只和其他扫描的训练表面核验，覆盖存在差异，残差由各组有支撑的回波计算。')
    out('\n## 分段航向与位移\n')
    srows=[]
    for k,m in maps.items():
        for key,seg in m['sections_s'].items():
            if seg:
                srows.append([k,key,*[f(seg.get(q)) for q in ('chord_error_m','along_m','orthogonal_m','yaw_error_deg','gyro_yaw_error_deg')],
                              f(seg['bg_rad_s']['mean'][2],7),' / '.join(f(a,5) for a in seg['ba_m_s2']['mean'])])
    tab(['组','区间 s','弦长差 m','沿弦 m','正交 m','相对航向差 °','陀螺积分航向差 °','均值 bg z rad/s','均值 ba xyz m/s²'],srows)
    out('沿弦为有符号误差，正交列为模长。对原始角速度统一中点积分，只更换记录或求解的偏置。积分误差用于诊断。')
    out('\n## 固定地图对照\n')
    count=sum(r['unavailable'] is None for r in matrix['rows'])
    out(f"预登记 {len(matrix['rows'])} 次冷启动，实际执行 {count} 次。各组分母均为 4，未运行的起点不计通过。")
    trows=[]
    for label, groups in loc.items():
        for mode,section in groups.items():
            group=list(section['trials'].values())
            tail=section['trials']['motion_239'].get('fixed_tail')
            trows.append([label,mode,mode_desc(mode),f"{section['passed']}/{section['denominator']}",
                sum(len(t['pose_errors']) for t in group) if tail else '—',
                section['wrong_count'] if tail else '—',section['overflows'] if tail else '—',
                '未运行' if not tail else ('冷启动失败' if tail['cold_start_failed'] else mark(tail['passed'])),
                pct(tail['valid_fraction']) if tail else '—'])
    tab(['图','组','开关变化','全局通过','发布帧','错误帧','输入溢出','239 s 尾窗','尾窗覆盖'],trows)
    out('每次 40 s，静止起点 189.80595 s。首发和首个错误列依次为相对首条处理进度的秒、平移误差 m、旋转误差 °。未发布时长按固定输入时间窗统计。局部锚点只作诊断。')
    rows=[]
    for label,mode,name,t in trials():
        if t.get('unavailable'):
            rows.append([label,mode,name,t['unavailable']]+['—']*11)
            continue
        m=t['metrics']
        rows.append([label,mode,name,m['verdict'],t['local_metrics']['verdict'],fmt_first(m.get('first_pose')),
                     f(m.get('first_correct_s')),f((t['first_stable'] or {}).get('start_s')),fmt_first(t['first_wrong']),t['wrong_count'],
                     f(t['longest_correct_s']),f(t['unpublished_s']),pct(t['fixed_tail']['valid_fraction']),
                     f(t['progress_lag_s']['max']),summarise(t)])
    tab(['图','组','起点','全局','局部','首发 s / m / °','首正确 s','首稳起点 s','首错 s / m / °','错误帧','最长正确 s','未发布 s','末 5 s','最大积压 s','主要前缀事件'],rows)

    out('## 候选与队列\n')
    out('启动统计覆盖全段。其余候选列只统计到首次实际提交。分类先检查生成及保留环节，错选和错提交两列仅覆盖有合格候选的情况。全局错误发布数以上表为准。搜索未完成及证据缺失保留单独类别。未生成、筛除和未能确认均按全局阈值判别。无远场列在同一批候选和图像上复核，单位为比较次数，不能计入冷启动通过数。')
    outcomes=[]
    queues=[]
    for label,mode,name,t in trials():
        if t.get('unavailable'):
            continue
        c=t['candidates']
        sched=c['schedule']
        comps=prefix(t)
        detail=[h for r in comps for h in r['hypotheses']]
        vis=Counter(h['visual'] for h in detail)
        counts=c['counts']
        votes=lambda key:sum(r[key]>=0 for r in comps)
        def band(index):
            return ' / '.join(str(sum(h['bands'][index][key] for h in detail)) for key in ('support','conflict','unknown'))
        directional=mode in ('L5','L6')
        assert sum(counts.values())==len(c['prefix'])
        assert not set(counts).difference(('incomplete','cancelled','unknown','no_generation','filtered','insufficient','wrong_choice','wrong_commit','correct_commit'))
        outcomes.append([label,mode,name,c['launches'],len(c['prefix']),counts.get('no_generation',0),counts.get('filtered',0),
                         counts.get('insufficient',0),sum(counts.get(v,0) for v in ('incomplete','cancelled','unknown')),
                         counts.get('wrong_choice',0),counts.get('wrong_commit',0),counts.get('correct_commit',0),len(comps),votes('winner'),votes('winner_without_far') if directional else '—',
                         band(0) if directional else '—',band(1) if directional else '—',
                         ' / '.join(str(vis[k]) for k in ('support','conflict','unknown')) if mode=='L6' else '—'])
        tail=t['fixed_tail']
        lag=t['progress_lag_s']
        queues.append([label,mode,name,' / '.join(str(t['queues'][k+'_peak']) for k in ('lidar','imu','image')),
                       t['input_overflow'],sched['replaced'],sched['skipped'],f(lag['p95']),f(lag['max']),f(lag['last']),
                       f(t['last_progress_skew_s']),f(tail['longest_gap_s']),tail['degradations'],ratio(tail['last_correct']),
                       resources(RUN/'localization'/label/mode/(name+'.resources'))])
    tab(['图','组','起点','启动','前缀','未生成','被筛除','未确认','截断或缺证','错选','错提交','正确提交','比较','选中','无远场选中','20–40 m','≥40 m','视觉'],outcomes)
    out('距离带及视觉列按支持 / 反证 / 未知显示，几何按各次比较的独立单元累加，视觉按逐假设的判别次数累加。多个时刻的相同单元可以出现在不同次比较中。')
    tab(['图','组','起点','峰值 雷达 / IMU / 图像','溢出','替换','跳过','积压 P95 s','最大 s','末积压 s','末进度减末雷达头 s','尾窗最长空白 s','降级次数','末帧正确','进程 s / MiB'],queues)
    out('积压按外部仿真时钟减处理时间戳计算。替换和跳过只统计复核任务，输入溢出另列。最后 5 秒以每次起点加 40 秒为终点，要求同时间与同一传感器周期的合格位姿。未进入跟踪的片段不能判定整圈恢复效果。')
    out('## 时序和拒绝原因\n')
    out('时序相关原因从每次运行的状态字段统计，同一原因可持续多帧。截断或取消的搜索保留最后一条理由。前缀列记录首次提交前的搜索结论和最后事件。')
    def compact(counter):
        return '，'.join(f'{k} ×{v}' for k,v in Counter(counter).most_common()) or '—'
    tab(['图','组','起点','时序相关状态','前缀搜索','前缀末事件'],(
        [l,m,n,compact(t['timing_failures']),
         compact([a.get('search_reason') or '未返回搜索' for a in t['candidates']['prefix']]),
         compact([a['reason'] or '无原因字段' for a in t['candidates']['prefix']])]
        for l,m,n,t in trials() if not t.get('unavailable')))
    out('\n## 文件与复算\n')
    out(f"真值文件 SHA-256 为 \`{data['reference_sha256']}\`。该文件只在评分和复算读取。每条位姿误差保存在评分文件的 \`localization → 地图 → 组 → trials → 起点 → pose_errors\`，候选前缀在同级 \`candidates\`。")
    out(f"\n[封存目录清单](../{RUN.name}/seal.json) · [求解结果与状态](../{RUN.name}/mapping/collection.json) · [36 个定位槽位](../{RUN.name}/localization/collection.json) · [复算日志](../degenerate_evidence/{RUN.name}/audit.log)")
    (DOC/'degenerate_tables.md').write_text('\n'.join(lines)+'\n')

if __name__=='__main__':
    controls()
