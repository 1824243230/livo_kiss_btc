import numpy as np
from scipy.spatial import cKDTree
import re
from pathlib import Path
log=Path('gated-trial/mapping/C5/solve.log').read_text()
arr=np.load('end.npz')
clouds={int(i):x for i,x in zip(arr['lidar'],np.split(arr['rays'],np.cumsum(arr['sizes'])[:-1]))}
def metric(a,b):
 d=cKDTree(b).query(a)[0]
 ok=d<.044
 ids=np.floor(np.arctan2(a[ok,1],a[ok,0])*4/np.pi).astype(int)
 return round(np.mean(ok),4),len(set(ids)),np.round(np.percentile(d,[50,90]),4)
ref=None
for i,q,t in re.findall(r'rest-gap (\d+) image=(\d+) scan=(\d+)',log.split('round=2')[0]):
 n=int(t)
 if n not in clouds:continue
 a=clouds[n]
 if ref is not None:print(i,metric(a,ref),metric(ref,a))
 ref=a
