import rosbag, json, hashlib, bisect, pathlib, csv
root=pathlib.Path("validation/hawkins_v2").resolve()
files=dict(sensor=root/"sensor.yaml",camera=root/"camera.yaml",mask=root/"input/valid_mask.png",bag=root/"input/outbound.bag",trajectory=root/"outbound/mapping/raw_trajectory.tum",observations=pathlib.Path(__file__).resolve().parent/"provisional2.csv")
with rosbag.Bag(str(files['bag'])) as b:
  images=[m.header.stamp.to_nsec() for _,m,t in b.read_messages(topics=['/camera_1/image_rect'])]
with files['observations'].open("w") as out:
  c=csv.writer(out,lineterminator="\n")
  c.writerow("stamp_ns,header_ns,correction_ns,bgx,bgy,bgz,bax,bay,baz,gx,gy,gz,vx,vy,vz,solved,admitted,reason,rank,calibration_id".split(','))
  poses=[list(map(float,row.split()[:4])) for row in files['trajectory'].read_text().splitlines()]
  for i,p in enumerate(poses):
    ns=min(images,key=lambda t:abs(t-int(p[0]*1e9)))
    assert abs(int(p[0]*1e9)-ns)<600
    lo,hi=poses[max(i-1,0)],poses[min(i+1,len(poses)-1)]
    c.writerow([ns,ns,0,-.000516,-.000084,.00035,0,0,0,0,0,-9.7946]+[(hi[j]-lo[j])/(hi[0]-lo[0]) for j in range(1,4)]+[1,1,"fixture",6,"hawkins_vlp16_mei"])
hashes={}
for k,f in files.items():
  h=hashlib.sha256()
  with f.open('rb') as b:
    while True:
      block=b.read(4096*1024)
      if not block: break
      h.update(block)
  hashes[k]=h.hexdigest()
files['observations'].with_suffix('.json').write_text(json.dumps(dict(**{k:str(v) for k,v in files.items()},sha256=hashes,calibration_id="hawkins_vlp16_mei",stop_ns=1517157350904154062),indent=2))
