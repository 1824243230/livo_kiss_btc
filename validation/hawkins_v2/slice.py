"""Make lossless time slices of the header-time-normalized bag."""
from prepare import HERE, DATA
import rosbag, rospy
import numpy as np
from collections import Counter
import json
import sys

gt=np.loadtxt(DATA/'ground_truth_path.csv',skiprows=1,delimiter=',')
t0=int((DATA/'ground_truth_path.csv').read_text().splitlines()[1].split(',')[0])
split=int(np.argmax(np.linalg.norm(gt[:,1:4]-gt[0,1:4],axis=1)))
turn=int((DATA/'ground_truth_path.csv').read_text().splitlines()[1+split].split(',')[0])
def stamp(t):
    return rospy.Time(t//10**9,t%10**9)
def extract(source,name,start,stop):
    out=HERE/'input'/(name+'.bag')
    if out.exists(): raise FileExistsError(out)
    count=Counter()
    tmp=out.with_suffix('.bag.partial')
    with rosbag.Bag(str(tmp),'w',compression='lz4') as dest:
        for topic,raw,t,header in source.read_messages(start_time=stamp(start),end_time=stamp(stop),raw=True,return_connection_header=True):
            if not count: first=t.to_nsec()
            count[topic]+=1
            dest.write(topic,raw,t,raw=True,connection_header=header)
            last=t.to_nsec()
    assert len(count)==3
    tmp.rename(out)
    stats=dict(t0=t0,turn=turn,requested_ns=[start,stop],recorded_ns=[first,last],count=count)
    out.with_suffix('.json').write_text(json.dumps(stats,indent=2)+'\n')
    print(name,stats,flush=True)
if __name__=='__main__':
    with rosbag.Bag(str(HERE/'input/livo.bag')) as source:
        if len(sys.argv)==1:
            extract(source,'outbound',0,turn-1)
        else:
            for arg in sys.argv[1:]:
                name,start,duration=arg.split(',')
                a=t0+round(float(start)*1e9)
                extract(source,name,a,a+round(float(duration)*1e9)-1)
