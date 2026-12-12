"""Recreate 0.25m mixed hit and free cells using the written ray data only."""
import sys, struct
import numpy as np
with open(sys.argv[1],'rb') as f:
 assert f.readline().startswith(b'SALIVO/RAY/ORB/3 ')
 n,v,h,w=struct.unpack('<QQII',f.read(24))
 f.seek(h*w,1)
 data=np.fromfile(f,dtype=[('id','<u8',(2,)),('o','<f4',(3,)),('p','<f4',(3,))],count=n)
def key(p):
 q=((p*4)//1).astype('i8')&0x1fffff
 return (q[:,0]<<42)|(q[:,1]<<21)|q[:,2]
o=data['o'].astype(float)
p=data['p'].astype(float)
k=key(p)
dist=np.linalg.norm(p-o,axis=1)
unit=(p-o)/dist[:,None]
ids,hfirst,inv=np.unique(k,return_index=True,return_inverse=True)
solid=np.zeros(len(ids),bool)
def apart(i,j):
 return (np.sum((o[i]-o[j])**2,axis=1)>=.01)|(np.sum((p[i]-p[j])**2,axis=1)>=.01)
solid[inv[apart(hfirst[inv],np.arange(n))]]=True
first=np.full(len(ids),n,dtype='i8');empty=np.zeros(len(ids),bool)
for j in np.arange(0,np.max(dist),.1875):
 idx=np.flatnonzero(dist>j+.5)
 a=key(o[idx]+j*unit[idx])
 cells=np.searchsorted(ids,a)
 b=np.minimum(len(ids)-1,cells)
 valid=ids[b]==a
 selected=b[valid]
 np.minimum.at(first,selected,idx[valid])
for j in np.arange(0,np.max(dist),.1875):
 idx=np.flatnonzero(dist>j+.5)
 a=key(o[idx]+j*unit[idx])
 cells=np.searchsorted(ids,a)
 b=np.minimum(len(ids)-1,cells)
 valid=ids[b]==a
 selected=b[valid]
 empty[selected[apart(idx[valid],first[selected])]]=True
print('rays',len(p),'end cells',len(ids),'solid',solid.sum(),'empty-and-hit',empty.sum(),'empty-and-solid',np.sum(empty&solid))
for name,mask in [('near',dist<=20),('middle',(dist>20)&(dist<40)),('far',dist>=40)]:
 cells=inv[mask]
 dup=np.unique(cells)
 print(name,'rays',len(cells),'mixed ray endpoints',empty[cells].sum(),'fraction',empty[cells].mean(),'unique end cells',len(dup),'mixed cells',empty[dup].sum(),'unmixed solid',np.sum((solid&~empty)[dup]))
