"""Supplementary descriptor diagnostic. Never imports a scorer or alters runtime inputs."""
import csv
from pathlib import Path
import json
import sys
import rosbag
import numpy as np
from visual_catalogue import catalogues
sys.path.insert(0,'/usr/lib/python3/dist-packages')
import cv2

assert cv2.__version__=='4.2.0'
cv2.setNumThreads(1)
print('OpenCV',cv2.__version__)
root = Path(sys.argv[1])
data = root.parent/'hawkins_v2/input'
p = json.loads((root/'localization/C/L6/localization/motion_239/actual.json').read_text())
mask = cv2.imread(p['/laserMapping/common/image_valid_mask'],cv2.IMREAD_GRAYSCALE)
assert mask.shape==(480,640)
matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
orb = cv2.ORB_create(1200)
maps = {key:(np.frombuffer(b''.join(desc for _,_,desc in rows),np.uint8).reshape(-1,32),
             np.floor(np.asarray([point for _,point,_ in rows])/.12).astype(int))
        for key,rows in catalogues.items()}

def count(label,features):
    if features is None or len(features)<18:
        return 0
    rows = catalogues[label]
    all_desc,voxels = maps[label]
    best = {}
    for m in matcher.match(all_desc,features):
        key = rows[m.queryIdx][0]
        if key not in best or m.distance < best[key].distance:
            best[key]=m
    used = set()
    keep = []
    for key in sorted(best):
        j = best[key].queryIdx
        cell = tuple(voxels[j])
        if cell not in used:
            used.add(cell)
            keep.append(j)
    chosen = all_desc[keep]
    if len(chosen)<18:
        return 0
    back = matcher.match(chosen,features)
    return sum(a.distance < .75*b.distance and back[a.trainIdx].trainIdx==a.queryIdx
               for a,b in matcher.knnMatch(features,chosen,k=2))

with (Path(__file__).parent/'final/retrieval.csv').open('w') as out:
    table = csv.writer(out)
    table.writerow(['trial','image_ns','descriptors','C_pairs','C5_pairs'])
    for trial in ('static_0','motion_155','motion_205','motion_239'):
        counts = []
        with rosbag.Bag(str(data/(trial+'.bag'))) as bag:
            for _,im,_ in bag.read_messages(topics=['/camera_1/image_rect']):
                assert im.encoding=='bgr8' and im.step==im.width*3
                frame = np.frombuffer(im.data,np.uint8).reshape(im.height,im.width,3)
                _,features = orb.detectAndCompute(frame,mask)
                row = [count(label,features) for label in ('C','C5')]
                counts.append(row)
                table.writerow([trial,im.header.stamp.to_nsec(),0 if features is None else len(features),*row])
        for label,n in zip(('C','C5'),np.array(counts).T):
            print(trial,label,len(n),'frames median,p95,max reciprocal pairs',np.percentile(n,[50,95,100]),'at least 18',sum(n>=18),flush=True)
