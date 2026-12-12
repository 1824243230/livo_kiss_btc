from pathlib import Path
import sys,yaml,csv,json,hashlib,collections,re
import numpy as np
work=Path(__file__).resolve().parent
observed=work/sys.argv[1]
mapping=work.parents[1]/'runs/main/mapping/C5/mapping'
digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
for name,h in json.loads((observed/'seal.json').read_text()).items():
    assert digest(observed/name)==h
assert digest(mapping/'offline_summary.yaml')==(mapping/'offline_summary.sha256').read_text().strip()
doc=yaml.safe_load((mapping/'offline_summary.yaml').read_text())
for name in ('keyframes.csv','raw_trajectory.tum'):assert digest(mapping/name)==doc['sha256'][name]
assert doc['sha256']['raw_trajectory.tum']==doc['input_sha256']['trajectory']
base=np.loadtxt(mapping/'raw_trajectory.tum')
keys=np.loadtxt(mapping/'keyframes.csv',skiprows=1,delimiter=',')
seals=[l.split() for l in (observed/'inspect.log').read_text().splitlines() if re.match('^[12] ',l)]
assert len(seals)==2
def read(file):
    with (observed/file).open() as rows:
        return list(csv.DictReader(rows))
states,planes,views=map(read,['states.csv','planes.csv','views.csv'])
for k,rec in enumerate(seals,1):
    ref=doc['iterations'][k-1]
    assert rec[1:4]==[ref[q+'_sha256'] for q in ('association','plane','vision')], rec
    assert list(map(int,rec[4:7]))==[ref[q] for q in ['plane_observations','visual_observations','cross_window_accepted']]
    assert float(rec[7])==ref['accepted_step']
    print('round',k,'verified association hashes',rec[1],'step',rec[-1])
    rows=[r for r in states if int(r['round'])==k]
    T=np.array([int(r['stamp']) for r in rows])
    t=(T-T[0])*1e-9
    assert len(T)==len(keys) and np.array_equal(T,np.loadtxt(mapping/'keyframes.csv',delimiter=',',usecols=[0],skiprows=1,dtype=np.int64))
    if k==1:
        indices=np.argmin(abs(base[:,0,None]-T*1e-9),axis=0)
        assert max(abs(base[indices,0]-T*1e-9))<1e-6
        x=base[indices,1:4]
    else:x=next_x
    next_x=np.array([[float(r[a]) for a in ('x','y','z')] for r in rows])
    if k==2:
        print('max split replay position difference m',np.linalg.norm(next_x-keys[:,1:4],axis=1).max())
    def grouped(records,name):
        d=collections.defaultdict(list)
        for r in records:
            if int(r['round'])!=k:continue
            assert T[int(r['frame'])]==int(r['stamp'])
            d[int(r[name])].append(r)
        return d
    tracks=grouped(planes,'plane')
    visual=grouped(views,'track')
    long=[];local=[]
    for key,m in tracks.items():
        f=np.array([int(r['frame']) for r in m])
        z=np.array([float(r['nz']) for r in m])
        h=1.-z*z
        g=np.where(np.diff(T[f])>4000000000)[0]
        if len(g)==0:
            local.append((f[0],f[-1],np.mean(h)))
            continue
        assert len(g)==1
        i=int(g[0]+1)
        # Conservative descriptive yaw sensitivity for the two sides.
        w=min(np.mean(h[:i]),np.mean(h[i:]))
        a,b=f[0],f[-1]
        path=np.linalg.norm(np.diff(x[a:b+1],axis=0),axis=1).sum()
        long.append((a,b,w,t[b]-t[a],np.linalg.norm(x[b]-x[a]),path,t[f[i]]-t[f[i-1]]))
    assert len(long)==ref['cross_window_accepted']
    data=np.asarray(long)
    print('track count',len(tracks),'long',len(long),'local',len(local),'strongly horizontal',sum(data[:,2]>=.5),'weak h²<.01',sum(data[:,2]<.01))
    for i,z in enumerate(['min-side mean h²','duration s','endpoint distance m','path m','gap s'],2):
        print(z,'min/median/p90/max',np.round(np.percentile(data[:,i],[0,50,90,100]),6))
    print('sum h²',data[:,2].sum())
    images=[(int(r[0]['frame']),int(r[-1]['frame']),1.) for r in visual.values()]
    print('image tracks',len(images),'max visual span s',max(t[b]-t[a] for a,b,_ in images))
    all_long=[m for m in images if t[m[1]]-t[m[0]]>4.]
    print('long visual tracks',len(all_long))
    def support(label,edges):
        coverage=np.zeros(len(t)-1)
        for a,b,*_ in edges:coverage[a:b]+=1
        holes=np.diff(np.r_[0,(coverage==0).astype(int),0])
        gaps=[(t[end]-t[start],start,end) for start,end in zip(np.where(holes==1)[0],np.where(holes==-1)[0])]
        print(label,'covered cuts',int(sum(coverage>0)),'/',len(coverage),'time s',round(sum(np.diff(t)[coverage>0]),3),'/',round(t[-1],3),'longest gap s and frame indices',max(gaps) if gaps else 'none')
    support('long planes',long)
    horizontal=[m for m in long if m[2]>=.5]
    support('long horizontal',horizontal)
    support('all long planes + long visual',long+all_long)
    support('long crossing spatial baseline >=10m',[m for m in long if m[4]>=10])
    support('all near and long horizontal',[m for m in local+long if m[2]>=.5])
    support('any plane or visual including near',local+long+images)
    with (work/(sys.argv[1]+'-edges-'+str(k)+'.csv')).open('w') as stream:
        writer=csv.writer(stream);writer.writerow(['start','end','min_mean_horizontal_squared','span_s','endpoint_distance_m','path_m','gap_s'])
        writer.writerows(long)
    # Treat each accepted plane as a hyperedge touching all actual
    # observation frames. Count connectivity without infilling time spans.
    def frames(items):
        return [int(r['frame']) for r in items]
    def connected(label,groups):
        par=list(range(len(t)))
        def root(u):
            while par[u]!=u: u=par[u]
            return u
        for group in groups:
            f=frames(group)
            for j in f[1:]:par[root(j)]=root(f[0])
        comp=collections.defaultdict(list)
        for i in range(len(t)):comp[root(i)].append(i)
        order=sorted(comp.values(),key=len,reverse=True)
        print(label,'components',len(comp),'isolated',sum(len(c)==1 for c in order),'largest sizes',list(map(len,order[:5])),'largest endpoints',order[0][0],order[0][-1],'root reaches last',root(0)==root(len(t)-1))
    long_all=[];long_yaw=[];all_yaw=[];axis=[];cut_axes=[[] for _ in range(len(t)-1)]
    for m in tracks.values():
        f=frames(m)
        n=np.array([[float(r[a]) for a in ('nx','ny','nz')] for r in m])
        h=(n[:,:2]**2).sum(axis=1)
        g=np.where(np.diff(T[f])>4000000000)[0]
        if not len(g):
            if h.mean()>=.5:all_yaw.append(m)
            continue
        long_all.append(m)
        i=int(g[0])+1
        if min(h[:i].mean(),h[i:].mean())<.5:continue
        all_yaw.append(m);long_yaw.append(m)
        v=n[:,:2].mean(axis=0)
        assert np.linalg.norm(v)>.1
        v=v/np.linalg.norm(v)
        axis.append(v)
        for j in range(f[0],f[-1]):cut_axes[j].append(v)
    assert len(long_yaw)==len(horizontal)
    connected('long all',long_all)
    connected('long horizontal',long_yaw)
    connected('horizontal including short',all_yaw)
    connected('horizontal including short + visual',all_yaw+list(visual.values()))
    connected('all planes + visual',list(tracks.values())+list(visual.values()))
    def axis_info(A):
        A=np.asarray(A)
        G=A.T@A/len(A)
        return np.linalg.eigvalsh(G)
    print('long horizontal mean nn^T spectrum',axis_info(axis))
    cut=[axis_info(m)[0] for m in cut_axes if m]
    print('long horizontal cuts count quantiles',np.percentile([len(m) for m in cut_axes if m],[0,10,50,90,100]))
    print('long horizontal supported cuts smaller eigenvalue p0/10/50/90/100',np.percentile(cut,[0,10,50,90,100]),'below 0.01',sum(x<.01 for x in cut))
    # Descriptive angular disagreement of the same fixed associations.
    from scipy.spatial.transform import Rotation
    if k==1:q=Rotation.from_quat(base[indices,4:8])
    else:q=next_q
    next_q=Rotation.from_quat(np.array([[float(row[j]) for j in ('qx','qy','qz','qw')] for row in rows]))
    change=next_q*q.inv()
    errs=[]
    for m in long_yaw:
        f=frames(m)
        i=np.where(np.diff(T[f])>4000000000)[0][0]+1
        n=np.array([[float(r[a]) for a in ('nx','ny','nz')] for r in m])
        def angle(n):
            a=n[:i,:2].mean(axis=0);b=n[i:,:2].mean(axis=0)
            return np.rad2deg(np.arctan2(a[0]*b[1]-a[1]*b[0],a@b))
        errs.append([angle(n),angle(change[f].apply(n))])
    for j,condition in enumerate(['before','after']):
        v=np.array(errs)[:,j]
        print('long horizontal azimuth residual deg',condition,'positive',int(sum(v>0)),'mean',np.mean(v),'absolute p50,p90',np.percentile(abs(v),[50,90]))
