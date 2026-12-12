from eval import *
base=H.parent/'hawkins_corridor/outbound/mapping'
import csv
def test(f,imu_bias,total=False):
 est=c.read_tum(f)
 s=est.times/1e9-t0
 eq=Rot.from_matrix(est.poses[:,:3,:3])
 p=est.poses[:,:3,3]
 gt_xyz=np.stack([np.interp(s,t,g[:,k+1]) for k in range(3)],axis=1)
 im=np.load(H/'imu.npz')['X']
 def d(y,x=np.diff(s)):
  return np.cumsum((y[1:]+y[:-1])*x.reshape(-1,1)*.5,axis=0)
 i=im[:,0];rate=im[:,1:4]-imu_bias
 intg=np.row_stack((np.zeros(3),d(rate,np.diff(i))))
 increment=np.diff(np.stack([np.interp(s,i,r) for r in intg.T],axis=1),axis=0)
 vec=(eq[:-1].inv()*eq[1:]).as_rotvec()
 err=eq[:-1].apply(increment-vec)[:,2]
 yaw=np.r_[0,np.cumsum(err)]
 if total: yaw=np.linspace(0,yaw[-1],len(yaw))
 corr=Rot.from_rotvec(np.column_stack([np.zeros(len(yaw)),np.zeros(len(yaw)),yaw]))
 pred=np.row_stack([p[:1],np.cumsum(corr[:-1].apply(np.diff(p,axis=0)),axis=0)])
 alt=c.fit_rigid(pred,gt_xyz)
 aligned=pred@alt[:3,:3].T+alt[:3,3]
 e=np.linalg.norm(aligned-gt_xyz,axis=1)
 print('bias',imu_bias,'angle_end',round(np.rad2deg(yaw[-1]),3),'RMSE',round(np.mean(e**2)**.5,3),'P95',round(np.quantile(e,.95),3))
if __name__=='__main__':
 for b in [np.zeros(3), np.array([-.0005,-.0001,.00035]),np.array([-.0005,-.0006,.0001])]:
  test(base/'raw_trajectory.tum',b)
  test(base/'raw_trajectory.tum',b,True)
