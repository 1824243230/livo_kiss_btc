"""Freeze Easy opportunities from reference geometry; score final graph constraints."""
import csv
import math
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
import ncd_common as c


def count_queries(rows, edges, graph_ok, roster_ok, coverage_ok):
    by_query={}
    for a,b,value in edges:
        by_query.setdefault(b,[]).append((a,value))
    counts=dict.fromkeys(('P','N','U','H','M','V'),0)
    details=[]
    for q,labels in rows.items():
        positives={a for a,v in labels.items() if v is True}
        possible={a for a,v in labels.items() if v is None}
        opportunity='P' if positives else ('U' if possible else 'N')
        outcome=None
        if positives:
            finals=by_query.get(q,[])
            if any(a in positives and v is True for a,v in finals):
                outcome='H'
            elif not graph_ok or any(a in (positives|possible) and v is None for a,v in finals):
                outcome='V'
            else:
                outcome='M'
            counts[outcome]+=1
        counts[opportunity]+=1
        details.append(dict(query=q,opportunity=opportunity,outcome=outcome,
                            eligible_targets=sorted(positives),unknown_targets=sorted(possible)))
    p,n,u,h,m,v=[counts[k] for k in ('P','N','U','H','M','V')]
    good=sum(val is True for _,_,val in edges)
    bad=sum(val is False for _,_,val in edges)
    unknown=len(edges)-good-bad
    complete=graph_ok and roster_ok and coverage_ok
    score=h/p if p and not v else None
    if bad or (complete and p and not edges):
        verdict='FAIL'
    elif not complete or not p or u or v or unknown:
        verdict='INSUFFICIENT'
    else:
        verdict='PASS' if h and score>=.5 else 'FAIL'
    return dict(counts,Q=len(rows),queries=details,verdict=verdict,correct_edges=good,
                wrong_edges=bad,unknown_edges=unknown,graph_complete=graph_ok,
                roster_complete=roster_ok,trajectory_coverage_ok=coverage_ok,
                recall=score,confirmed_ratio=h/p if p else None,
                lower_bound=h/(p+u) if roster_ok and p+u else None,
                coverage=(p+n)/len(rows) if roster_ok and rows else None,
                precision=good/(good+bad) if good+bad else None)


def compare_tracks(off,on,truth):
    matched=[]
    for stamp,p in zip(off.times,off.poses):
        other,ref=on.at(stamp),truth.at(stamp)
        if other is not None and ref is not None:
            matched.append((p,other,ref))
    if len(matched)<3:
        raise ValueError('too few common trajectory timestamps')
    result={'samples':len(matched),'excluded':len(off.times)-len(matched)}
    ref=np.array([g for _,_,g in matched])
    for col,k in enumerate(('loop_off','loop_on')):
        poses=np.array([r[col] for r in matched])
        t=c.fit_rigid(poses[:,:3,3],ref[:,:3,3])
        ds=[c.errors(g,t@p)[0] for g,p in zip(ref,poses)]
        result[k]=dict(ate_rmse_m=float(np.sqrt(np.mean(np.square(ds)))),
                       endpoint_error=c.errors(np.linalg.inv(ref[0])@ref[-1],np.linalg.inv(poses[0])@poses[-1]))
    return result


def lap_boundary(truth):
    # Choose the closest return to the starting place in the middle half of travelled distance.
    xyz=truth.poses[:,:3,3]
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(xyz,axis=0),axis=1))]
    mask=(arc>=.25*arc[-1])&(arc<=.75*arc[-1])
    ids=np.flatnonzero(mask)
    if not len(ids) or arc[-1]<1:
        raise ValueError('insufficient path to identify two laps')
    distances=np.linalg.norm(xyz[ids]-xyz[0],axis=1)
    i=int(np.argmin(distances))
    if distances[i]>8:
        raise ValueError('ambiguous lap boundary; supply an independently chosen timestamp')
    return int(truth.times[ids[i]])


def coverage(track,truth,split):
    lo,hi=map(int,(truth.times[0],truth.times[-1]))
    stamps=track.times
    gaps=[[int(a),int(b)] for a,b in zip(stamps,stamps[1:]) if b-a>c.NS]
    head=max(0,int(stamps[0])-lo)
    tail=max(0,hi-int(stamps[-1]))
    return dict(ok=bool(head<=5*c.NS and tail<=c.NS and stamps[0]<split<stamps[-1] and not gaps),
                head_s=head/c.NS,tail_s=tail/c.NS,gaps_ns=gaps)


def snapshot_ns(seconds):
    # Multiplying Unix epoch seconds by 1e9 in double rounds twice.
    fraction, whole = math.modf(seconds)
    return int(whole)*c.NS + round(fraction*c.NS)


def precise_anchor(row, snapshot):
    legacy = c.ns(row['timestamp'])
    if row.get('stamp_schema'):
        if row.get('stamp_issue'):
            raise ValueError(row['stamp_issue'])
        if row['stamp_schema'] != '2' or row['clock_domain'] != 'imu':
            raise ValueError('unsupported anchor clock')
        stamp = int(row['stamp_ns'])
        source = row['stamp_source']
        if source == 'cam0_header':
            header, correction = int(row['header_ns']), int(row['correction_ns'])
            if stamp != header + correction:
                raise ValueError('anchor correction differs from header plus offset')
        elif source != 'graph_snapshot_double':
            raise ValueError('unknown anchor time source')
    else:
        if snapshot is None:
            raise ValueError('rounded timestamp only')
        xyz = [float(row['raw_'+k]) for k in 'xyz']
        if not np.allclose(xyz, snapshot[1:4], atol=1e-6, rtol=0):
            raise ValueError('snapshot raw position differs')
        stamp, source = snapshot_ns(snapshot[0]), 'graph_snapshot_double'
    if snapshot is not None:
        xyz=[float(row['raw_'+k]) for k in 'xyz']
        if not np.allclose(xyz,snapshot[1:4],atol=1e-6,rtol=0):
            raise ValueError('snapshot raw position differs')
        if abs(stamp-snapshot_ns(snapshot[0]))>500:
            raise ValueError('precise time contradicts graph snapshot')
    if abs(stamp-legacy) > 5_100_000:
        raise ValueError('anchor identity outside legacy rounding interval')
    return stamp, source


def freeze_labels(folder,truth,split,stamp_protocol='legacy'):
    if stamp_protocol not in ('legacy','precise'):
        raise ValueError('unknown stamp protocol')
    summary=c.read_json(folder/'backend_summary.json')
    stamps={}
    anchor_errors=[]
    stamp_records=[]
    unknown_stamps=set()
    snapshot=[]
    if stamp_protocol=='precise' and (folder/'graph_snapshot.txt').is_file():
        with (folder/'graph_snapshot.txt').open() as stream:
            count=int(next(stream).split()[0])
            snapshot=[list(map(float,next(stream).split())) for _ in range(count)]
    with (folder/'submaps.csv').open() as f:
        for line,row in enumerate(csv.DictReader(f),2):
            try:
                ident=int(row['id'])
                if ident in stamps:
                    stamps[ident]=None
                    raise ValueError('duplicate ID %d'%ident)
                stamps[ident]=None
                legacy=c.ns(row['timestamp'])
                stamps[ident]=legacy
                if row.get('stamp_issue')=='missing or duplicate legacy row':
                    raise ValueError(row['stamp_issue'])
                source='legacy_12g'
                if stamp_protocol=='precise':
                    ref=snapshot[ident] if 0<=ident<len(snapshot) else None
                    stamps[ident],source=precise_anchor(row,ref)
                stamp_records.append(dict(id=ident,legacy_ns=legacy,stamp_ns=stamps[ident],
                    source=source,clock_domain='imu',header_ns=row.get('header_ns'),
                    correction_ns=row.get('correction_ns')))
            except (ValueError,TypeError,KeyError) as exc:
                anchor_errors.append(dict(line=line,id=row.get('id'),reason=str(exc)))
                if row.get('id','').isdigit():
                    unknown_stamps.add(int(row['id']))
    nodes=[(i,t) for i,t in stamps.items() if t is not None]
    ids=[i for i,_ in nodes]
    missing_ids=sorted(set(range(summary['submaps']))-set(ids))
    roster=(not anchor_errors and summary['finished'] and summary['skipped_frames']==0
            and ids==list(range(summary['submaps'])) and all(b[1]>a[1] for a,b in zip(nodes,nodes[1:]))
            and any(t<split for _,t in nodes) and any(t>=split for _,t in nodes))
    poses={i:truth.at(stamp) if truth is not None and i not in unknown_stamps else None for i,stamp in nodes}
    @lru_cache(maxsize=64)
    def cloud(i):
        xyz=c.read_cloud(folder/'submaps'/('%d.pcd'%i))
        if not len(xyz):
            raise ValueError('empty submap '+str(i))
        p=poses[i]
        world=c.voxel(xyz@p[:3,:3].T+p[:3,3])
        return world,cKDTree(world)
    pairs=[]
    for index,(b,tb) in enumerate(nodes):
        for a,ta in nodes[:index]:
            pair=dict(a=a,b=b)
            pa,pb=poses[a],poses[b]
            if a in unknown_stamps or b in unknown_stamps:
                pair.update(label=None,reason='unresolved anchor timestamp')
            elif tb-ta<30*c.NS:
                pair.update(label=False,reason='temporal exclusion')
            elif pa is None or pb is None:
                pair.update(label=None,reason='missing IMU reference at anchor')
            elif np.linalg.norm(pa[:3,3]-pb[:3,3])>8:
                pair.update(label=False,reason='anchor distance')
            else:
                try:
                    x,xt=cloud(a)
                    y,yt=cloud(b)
                    ratios=[float(np.mean(xt.query(y)[0]<=.4)),float(np.mean(yt.query(x)[0]<=.4))]
                    pair.update(label=min(ratios)>=.35,overlap=ratios,reason='bidirectional overlap')
                except (OSError,ValueError,KeyError) as e:
                    pair.update(label=None,reason=str(e))
            pairs.append(pair)
    result=dict(nodes=nodes,pairs=pairs,roster_ok=roster,split_ns=split,anchor_errors=anchor_errors,missing_ids=missing_ids,
                backend=summary,anchors={str(i):None if p is None else p.tolist() for i,p in poses.items()})


    if stamp_protocol=='precise':
        result['stamp_records']=stamp_records
    return result


def score_graph(folder,labels,coverage_ok,fixed_laps=None):
    nodes=dict(labels['nodes'])
    split=labels['split_ns']
    lookup={(r['a'],r['b']):r['label'] for r in labels['pairs']}
    if fixed_laps is None:
        first=[a for a,ta in nodes.items() if ta<split]
        second=[b for b,tb in nodes.items() if tb>=split]
    else:
        first,second=fixed_laps
        if len(set(first)|set(second))!=len(first)+len(second):
            raise ValueError('duplicate or overlapping lap roster')
    rows={b:{a:lookup.get((a,b)) for a in first} for b in second}
    allowed_ids=set(nodes) if fixed_laps is None else set(first)|set(second)
    measurements={}
    problems=[]
    try:
        with (folder/'graph_edges.csv').open() as f:
            for line,row in enumerate(csv.DictReader(f),2):
                try:
                    flag=int(row['loop'])
                    if flag not in (0,1): raise ValueError('invalid loop flag')
                    if not flag: continue
                    a,b=int(row['a']),int(row['b'])
                    if a==b or a not in allowed_ids or b not in allowed_ids:
                        raise ValueError('invalid graph endpoints')
                    p=c.pose([float(row[k]) for k in ('tx','ty','tz')],[float(row[k]) for k in ('qx','qy','qz','qw')])
                    if a>b:
                        a,b,p=b,a,np.linalg.inv(p)
                    if (a,b) in measurements:
                        old=measurements[a,b]
                        if old is None or not np.allclose(old,p,atol=1e-5):
                            problems.append('conflicting edge %d,%d'%(a,b))
                            measurements[a,b]=None
                    else:
                        measurements[a,b]=p
                except (ValueError,TypeError,KeyError) as e:
                    problems.append("graph row %d: %s"%(line,e))
    except (OSError,ValueError,TypeError,KeyError) as e:
        problems.append(str(e))
    if len(measurements)!=labels['backend']['loop_edges']:
        problems.append('unique loop count differs from backend_summary')
    edges=[]
    details=[]
    for (a,b),p in measurements.items():
        label=lookup.get((a,b))
        pa,pb=[labels['anchors'].get(str(k)) for k in (a,b)]
        residual=None
        if p is not None and pa is not None and pb is not None:
            residual=c.errors(np.linalg.inv(pa)@pb,p)
        valid=None
        if p is not None and label is False:
            valid=False
        elif residual is not None and (residual[0]>.5 or residual[1]>5):
            valid=False
        elif residual is not None and label is True:
            valid=True
        edges.append((a,b,valid))
        details.append(dict(a=a,b=b,correct=valid,pose_error=residual,place=label))
    result=count_queries(rows,edges,not problems,labels['roster_ok'],
                         bool(coverage_ok and labels['backend']['finished'] and labels['backend']['skipped_frames']==0))
    result.update(edges=details,export_errors=problems,anchor_errors=labels.get('anchor_errors',[]),
                  missing_anchor_ids=labels.get('missing_ids',[]))
    if result['P']==0 and result['U']:
        result['lower_bound_condition']='conditional on at least one genuine opportunity'
    return result
