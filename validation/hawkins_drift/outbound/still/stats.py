from pathlib import Path
import numpy as np,cv2
from scipy.spatial import cKDTree
cv2.setNumThreads(1)
mask=cv2.imread('../../../hawkins_v2/input/valid_mask.png',0)
mask=cv2.erode(mask,np.ones((15,15),np.uint8))
print('window_s n gyroMax gyroRms accRms count flow_p50_px p90_px geom_p50_m p90_m gyroMean_(mrad/s) accMean_(m/s2)')
for label in ['start','middle','end']:
 d=np.load(label+'.npz')
 t0=d['t0'];t=d['imu'][:,0]*1e-9;u=d['imu'][:,1:]
 l=(d['lidar']-t0)*1e-9;c=(d['camera']-t0)*1e-9
 b=np.split(d['rays'],np.cumsum(d['sizes'])[:-1]);f=d['frames']
 for a in np.arange(np.ceil(t[0]*2)/2,t[-1]-.97,.5):
  data=u[(t>=a)&(t<a+1.)]
  nw=np.linalg.norm(data[:,:3],axis=1)
  i=np.argmin(abs(c-a));j=np.argmin(abs(c-a-1.))
  p=cv2.goodFeaturesToTrack(f[i],200,.012,14,mask=mask)
  if p is None:continue
  q,v,e=cv2.calcOpticalFlowPyrLK(f[i],f[j],p,None)
  r,w,_=cv2.calcOpticalFlowPyrLK(f[j],f[i],q,None)
  m=((v*w>0)&(e<18)).flatten() & (np.linalg.norm(r[:,0]-p[:,0],axis=1)<.8)
  flow=np.linalg.norm(q[m,0]-p[m,0],axis=1)
  fi=np.percentile(flow,[50,90]) if len(flow)>0 else [-1,-1]
  ii=np.argmin(abs(l-a));jj=np.argmin(abs(l-a-1.))
  dist=cKDTree(b[ii]).query(b[jj][::10])[0]
  print('%5.1f %3d %6.4f %6.4f %6.4f %3d %5.2f %5.2f %5.3f %5.3f  %6.3f %6.3f %6.3f %7.4f %7.4f %7.4f'%(a,len(data),nw.max(),np.linalg.norm(np.std(data[:,:3],axis=0)),np.linalg.norm(np.std(data[:,3:],axis=0)),len(flow),*fi,*np.percentile(dist,[50,90]),*(np.mean(data[:,:3],axis=0)*1000),*np.mean(data[:,3:],axis=0)))
