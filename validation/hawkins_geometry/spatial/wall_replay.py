"""Read only near-field LiDAR returns and local motion recorded at verification."""
from pathlib import Path
import json,sys,yaml
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation,Slerp

folder=Path(sys.argv[1])
attempt=int(sys.argv[2])
bag=Path(sys.argv[3])
params=json.loads((folder/'params.json').read_text())
get=lambda key:params['/laserMapping/'+key]
records=[json.loads(s) for s in (folder/'verification.jsonl').read_text().splitlines() if '"event":"compare"' in s]
rows={r['scan_id']:r for r in records if r['attempt']==attempt}
grav=yaml.safe_load((folder/'queries'/f'{attempt}.yaml').read_text())['gravity']
assert set(rows) and np.linalg.norm(grav)>.99
out=sys.stdout.buffer
out.write(np.array(grav,'<f8').tobytes())
t=np.array([r['stamp'] for r in rows.values()])
x=np.array([r['relative'] for r in rows.values()])
R=Rotation.from_quat(x[:,3:])
rots=Slerp(t,R)
with rosbag.Bag(str(bag)) as source:
 for _,m,_ in source.read_messages(topics=['/velodyne_points']):
  sid=m.header.stamp.to_nsec()
  if sid not in rows:continue
  row=rows[sid]
  data=np.ndarray((m.width*m.height,3),'<f4',m.data,0,(m.point_step,4))
  offsets=np.ndarray(m.width*m.height,'<f4',m.data,18,(m.point_step,))
  assert m.fields[-1].name=='time' and m.fields[-1].offset==18
  keep=(np.arange(len(data))%get('preprocess/point_filter_num')==0)
  keep&=(np.linalg.norm(data,axis=1)>=get('preprocess/blind'))
  keep&=(np.linalg.norm(data,axis=1)<=get('localization/query_radius'))
  pts=data[keep]
  qtime=np.clip(m.header.stamp.to_sec()+offsets[keep].astype(float),t[0],t[-1])
  te=row['stamp']
  pos=np.array([np.interp(qtime,t,x[:,j])for j in range(3)]).T
  corrected=rots(te).inv().apply(rots(qtime).apply(pts)+pos-row['relative'][:3])
  out.write(np.array([sid],'<u8').tobytes())
  out.write(np.array(row['relative'],'<f8').tobytes())
  out.write(np.array([len(pts)],'<u8').tobytes())
  out.write(corrected.astype('<f4').tobytes())
