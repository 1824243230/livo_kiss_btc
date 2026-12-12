"""Cross-check summarized scores against mapper files and captured ROS topics."""
import json
import re
from collections import Counter
import rosbag
from prepare import HERE
from score_loop import c, table

def check():
    result=c.read_json(HERE/'results.json')
    assert not result['missing']
    m=result['loop']
    assert m['status']=='SCORED' and m['backend']['finished'] and m['backend']['skipped_frames']==0
    assert m['graph_issues']==[] and not m['unassociated_anchors']
    folder=HERE/'full/mapping'
    edges=table(folder/'graph_edges.csv')
    assert len(edges)==m['backend']['submaps']-1+m['backend']['loop_edges']
    assert m['backend']['submaps']==len(list((folder/'submaps').glob('*.pcd')))
    assert sum(int(e['loop']) for e in edges)==m['backend']['loop_edges']
    assert len(table(folder/'loops.csv'))==len(table(HERE/'full/btc_replay/queries.csv'))
    s=m['return_vs_outbound']
    assert s['Q']==s['P']+s['N']+s['U'] and s['P']==s['H']+s['M']+s['V']
    assert s['P']==sum(result['btc_replay']['true_revisits']['stages'].values())
    assert s['coverage']==1 and len(table(folder/'backend_timing.csv'))==m['backend']['submaps']
    print('Graph and reference labels:',s['Q'],'return queries,',s['P'],'positives,',s['H'],'hits.')
    extractor=r'\[ SENSOR INPUT \] (\w+) count=(\d+) first_ns=(\d+) last_ns=(\d+) stamp_hash=(\d+)'
    def sensor_lines(name):
        log=(HERE/name/'mapping.log').read_text(errors='replace')
        assert '[ DIRECT BAG ] finished:' in log and 'queue_evictions=0' in log
        return re.findall(extractor,log)
    assert sensor_lines('off')==sensor_lines('full') and len(sensor_lines('off'))==3
    assert result['off']['identical_frontend']
    print('Off/on sensor counts and timestamp digests match. Raw trajectories identical.')
    for name,r in result['localization'].items():
        d=HERE/'localization'/name
        assert r['capture']['complete'] and r['capture']['sim_time'] and not r['clock_error']
        assert r['counts_match'] and r['metrics']['processed_duration_s']>=35
        assert result['outbound_map_fit']['last_ns']<r['capture']['begin']*c.NS
        assert r['metrics']['verdict'] in ('PASS','FAIL')
        with rosbag.Bag(str(d/'evidence.bag')) as b:
            counts=Counter()
            valid=0
            for topic,msg,stamp in b.read_messages():
                counts[topic]+=1
                if topic=='/localization/progress' and msg.valid: valid+=1
        assert counts['/localization/pose']==r['pose_messages']
        assert counts['/localization/progress']==r['progress_frames'] and valid==r['valid_progress']
        assert counts['/localization/status']==sum(r['status_reasons'].values())
        assert counts['/clock']>0
        log=(d/'launch.log').read_text(errors='replace')
        sensors={k:int(n) for k,n,*rest in re.findall(extractor,log)}
        assert sensors==dict(camera=r['observed']['/camera_1/image_rect'],imu=r['observed']['/imu/data'],lidar=r['observed']['/velodyne_points'])
        assert 'queue_evictions=0' in log
        print(name,'progress',r['progress_frames'],'valid',valid,'poses',r['pose_messages'],'global queries',len(r['queries']),'verdict',r['metrics']['verdict'])
    a=result['localization']['return']['queries'][0]['sha256']
    assert a==result['localization']['static_0']['queries'][0]['sha256']==c.read_json(HERE/'static_search/result.json')['query_sha256']
    print('Shared static query confirmed. Evidence checks complete.')
if __name__=='__main__': check()
