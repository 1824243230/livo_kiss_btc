#!/usr/bin/python3
"""Read two sealed Hawkins runs after audit. Emit the report's numerical appendix."""
import sys
from pathlib import Path

from run_comparison import check_seal, digest, read


def f(x, precision=3):
    return '—' if x is None else f'{x:.{precision}f}'


def pct(x):
    return '—' if x is None else f'{100*x:.1f}%'


def pair(block, key):
    return f(block['translation_m'][key])+' / '+f(block['rotation_deg'][key])


def table(labels, rows):
    print('| '+' | '.join(labels.split())+' |')
    print('|'+'---|'*len(labels.split()))
    for row in rows:
        assert len(row)==len(labels.split())
        print('| '+' | '.join(map(str,row))+' |')
    print()


def measurements(p):
    print('## 去程建图\n')
    print('每格双数依次为平移 m 和旋转 °。相对误差为对应时间间隔的 RMSE。每份地图与参考轨迹拟合一次固定尺度刚体变换，定位沿用该变换。\n')
    table('组 关联帧数 缺失 RMSE P95 最大误差 5s相对 30s相对 首尾相对', [
        (g,x['fit']['samples'],len(x['missing']),*(pair(x['fit'],k) for k in ('rmse','p95','max')),
         *(pair(x['rpe_s'][dt],'rmse') for dt in ('5','30')),
         ' / '.join(map(f,x['fit']['endpoint_relative_error_m_deg']))) for g,x in p['maps'].items()])
    print('正数为误差下降。综合改善需要同一时间集、平移两项均降低且旋转 P95 不增加。\n')
    table('对照 共同帧数 ΔRMSE(m) ΔP95(m) ΔP95(°) 改善', [
        (g,x['common_samples'],*(f(x['gain'][k]) for k in ('rmse_m','p95_m','p95_deg')),
         '是' if x['improved'] else '否') for g,x in p['comparisons'].items()])
    print('区间按采集起点计时。端点距离差为估计弦长减去参考弦长，与区间相对位姿误差分列。\n')
    table('组 区间(s) RMSE 区间相对位姿误差 端点距离差(m)', [
        (g,t,pair(z,'rmse'),' / '.join(map(f,z['relative_m_deg'])),f(z['chord_error_m']))
        for g,x in p['maps'].items() for t,z in x['sections_s'].items()])
    print('## 在线处理\n')
    print('1× 外部观察器从收到图像到收到里程计的单调时钟差。积压为待响应的图像帧数。\n')
    rows=[]
    for g,x in p['front'].items():
        t=x['timing']
        backend=x['backend']
        received=backend['frames']-backend['withheld_frames']-backend['skipped_frames']
        rows.append((g,t['published_frames'],received,t['dropped_frames'],f(t['initial_wait_s']),
                     *(f(t[k+'_ms'],2) for k in ('p50','p95','p99')),t['peak_backlog_frames'],
                     '是' if t['sustained_growth'] else '否'))
    table('组 发布 子图实收 丢帧 初始等待(s) P50(ms) P95(ms) P99(ms) 峰值积压 持续增长',rows)
    print('子图实收按后端总数扣除暂缓与跳过帧。A 的首帧用于引导，旧版逐帧求解记录将其标为 blocked，后端实际接收。\n')


def positioning(location):
    print('## 全部冷启动\n')
    print('时间单位为秒，从首个处理进度时刻起算。最长有效按有对应位姿的连续发布统计，不附加精度条件。覆盖为 0.5 s 评分槽覆盖。越界为全部超限位姿数。空项表示未出现。\n')
    rows=[]
    for g,v in location.items():
        for name,x in v['trials'].items():
            m=x['metrics']
            rows.append((g,name,m['verdict'],x['pose_messages'],len(m['false_fixes']),m['unscorable'],
                         f(x['first_valid_s']),f(m['first_correct_s']),f(x['longest_valid_s']),
                         pct(m['valid_coverage']),x['tail']['last_state']))
    table('组 片段 全局判定 发布 越界 缺证 首发 首次正确 最长有效 覆盖 末态',rows)
    print('## 已发布位姿的全局误差\n')
    print('双数依次为平移 m 和旋转 °。无可评分位姿时保留空项，不能记为零误差。\n')
    rows=[]
    for g,v in location.items():
        for name,x in v['trials'].items():
            m=x['metrics']
            first=m.get('first_pose')
            initial=(f(first['translation_m'])+' / '+f(first['rotation_deg'])) if first else '—'
            stats=[pair(m,k) if m['sample_count'] else '—' for k in ('rmse','p95','max')]
            rows.append((g,name,m['sample_count'],initial,*stats))
    table('组 片段 评分帧数 首次误差 RMSE P95 最大值',rows)
    print('## 239 s 片段\n')
    print('首次降级与首次恢复按整段进度变化计时。末 5 s 的有效率按时长积分，单次进度最多延续 0.5 s。降级时长按实际状态起止积分，未发布区间为整段有效发布区间的补集。\n')
    rows=[]
    for g,v in location.items():
        x=v['trials']['motion_239']
        z=x['tail']
        changes=x['state_changes']
        end=x['metrics']['processed_duration_s']
        secs=sum(b['seconds']-a['seconds'] for a,b in zip(changes,changes[1:]+[dict(seconds=end)])
                 if a['state']=='DEGRADED')
        gaps=[]
        prev=0.
        for w in x['tracking_windows']:
            if w['start_s']>prev:
                gaps.append((prev,w['start_s']))
            prev=w['start_s']+w['duration_s']
        if end>prev:
            gaps.append((prev,end))
        rows.append((g,f(z['first_degraded_s']),f(z['first_recovery_s']),f(secs),
                     pct(z['valid_fraction']),f(z['longest_gap_s']),z['last_state'],
                     '、'.join(f(a)+'–'+f(b) for a,b in gaps)))
    table('组 首次降级 首次恢复 降级时长 末5s有效 最长空窗 末态 未发布区间',rows)


def loops(p,base):
    print('## 全程回环\n')
    print('每个回程查询最多计一次命中。表中列回程对去程的机会和边，ATE 与首尾误差使用完整轨迹。双数为平移 m 和旋转 °。\n')
    rows=[]
    by_source=[]
    for g,x in p['loops'].items():
        if g=='off':
            rows.append((g,*(['—']*6),pair(x['raw'],'rmse'),'—',' / '.join(map(f,x['raw']['endpoint_relative_error_m_deg']))))
            continue
        m=x['return_vs_outbound']
        t=x['trajectory']
        rows.append((g,m['P'],m['H'],pct(m['recall']),m['correct_edges'],m['wrong_edges'],m['unknown_edges'],
                     pair(t['raw'],'rmse'),pair(t['optimized'],'rmse'),
                     ' / '.join(map(f,t['optimized']['endpoint_relative_error_m_deg']))))
        for k,v in x['diagnostics']['sources'].items():
            by_source.append((g,k,v['proposed'],v['final'],v['correct'],v['correct_queries']))
    table('模式 机会 命中 召回 正确边 误边 未定边 原始RMSE 优化RMSE 最终首尾误差',rows)
    print('下表按全程候选端点去重。同一边可由多个来源提出，来源之间不能相加。\n')
    table('模式 来源 候选对 最终边 正确边 正确查询',by_source)
    def endpoints(g):
        return {(x['a'],x['b']) for x in read(base/'L'/g/'loop_score/edges.json') if x['correct']}
    a,b=endpoints('original'),endpoints('extended')
    print(f'扩展组与原组合共同保留 {len(a&b)} 条正确边，新增 {len(b-a)} 条，失去 {len(a-b)} 条。')


if __name__=='__main__':
    first,second=[Path(x).absolute() for x in sys.argv[1:]]
    for folder in (first,second):
        check_seal(folder)
    p,q=[read(folder/'results.json') for folder in (first,second)]
    assert read(second/'protocol.json')['base_seal']==digest(first/'seal.json')
    assert p['stage']=='p0' and q['stage']=='p1' and p['reference_sha256']==q['reference_sha256']
    print('# Hawkins Long Corridor 数值附表\n')
    print(f'建图批次 `{first.name}`，定位与回环批次 `{second.name}`。\n')
    print('仅一次采集。组名、评分规则与限制见[验证报告](observability_report.md)。\n')
    measurements(p)
    positioning({**p['localization'],**q['localization']})
    loops(q,second)
