"""Independent scoring for frozen identical scan intervals, including time inside search."""
import argparse
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

home=Path(__file__).resolve().parent
sys.path.insert(0,str(home.parent/'diagnosis'))
from drift import extrinsics, check_seal, read, require, Reference, REFERENCE, digest, c


def summarize(root, name, attempt, files):
    result=read(root/'results.json')
    require(result['reference_sha256']==digest(REFERENCE),'reference drift')
    truth=Reference(REFERENCE)
    folder=root/'localization/C5/L6/localization'/('motion_'+name)
    T=extrinsics(folder)
    anchor=next(p['anchor_ns'] for p in result['localization']['trials']['motion_'+name]['candidates']['prefix']
                if p['attempt']==attempt)
    first=np.linalg.inv(truth.at(anchor)@T)
    n=min(map(len,files))
    require(np.array_equal(files[0][:n,:2],files[1][:n,:2]),'different scan sequence')
    relative=np.stack([first@truth.at(anchor+int(np.rint(t*1e9)))@T for t in files[0][:n,1]])
    print('motion',name,'common samples',n,'including first frame, compared at identical start and scan times')
    for key,table in zip(['previous','updated'],files):
        d=table[:n,2:5]-relative[:,:3,3]
        error=np.linalg.norm(d,axis=1)
        measured=Rotation.from_quat(table[:n,8:12])
        reference=Rotation.from_matrix(relative[:,:3,:3])
        rot=np.degrees((measured*reference.inv()).magnitude())
        def rms(x): return np.sqrt(np.mean(x*x))
        for horizon in sorted({h for h in (1.,5.,10.,20.,table[n-1,1]) if h<=table[n-1,1]}):
            mask=(table[:n,1]>0)&(table[:n,1]<=horizon)
            k=np.where(mask)[0][-1]
            print('%s through %.3f s n=%d rms_m=%.4f rms_deg=%.4f p95_m=%.4f last_m=%.4f xyz_m='%
                  (key,table[k,1],k,rms(error[mask]),rms(rot[mask]),np.percentile(error[mask],95),error[k]),
                  np.round(d[k],4))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--observer',action='store_true')
    mode.add_argument('--final',action='store_true')
    args=parser.parse_args()
    source=args.root.resolve()
    check_seal(source)
    manifests=['sealed.sha256']
    if args.observer: manifests.append('obs.sha256')
    if args.final: manifests.extend(['obs.sha256','robust.sha256'])
    for manifest in manifests:
        for line in (home/manifest).read_text().splitlines():
            expected,file=line.split(None,1)
            require(digest(Path(file))==expected,'stream file changed')
    if args.final:
        for name in ['155','205','239']:
            prior='launch' if name=='155' else 'baseline'
            files=[np.loadtxt(home/(tag+'-'+name+'.dat')) for tag in [prior,'robust']]
            print('old vs final',name,'frames available',list(map(len,files)))
            summarize(source,name,1,files)
            if name=='155':
                print('first change vs final',name)
                summarize(source,name,1,[np.loadtxt(home/'main-155.dat'),files[1]])
        sys.exit(0)
    for name,attempt in [('205',1),('155',1 if args.observer else 5)]:
        tags=(['fixed' if name=='205' else 'main','obs'] if args.observer else ['baseline','fixed'])
        files=[np.loadtxt(home/(tag+'-'+name+'.dat')) for tag in tags]
        summarize(source,name,attempt,files)
