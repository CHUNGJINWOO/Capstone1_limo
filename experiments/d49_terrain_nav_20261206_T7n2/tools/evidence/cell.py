# [d49 근거 사본] 특정 지도 칸을 가까이/멀리서 본 장면을 비교한 일회용 스크립트(12-05 "거리 비례 편향" 반증에 사용).
# 원리: 같은 지도 칸의 깊이 점 높이를 관측 거리별로 나눠 본다. 움직이는 물체(사람·의자)가 섞이면 거리 편향처럼 보인다.
import sys, sqlite3, glob, numpy as np, cv2
sys.path.insert(0,'terrain'); import data as D
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
rec=D.Recording('west2')
hits=[]
for i,t in enumerate(rec.frames_t):
    x,y,h=rec.map_pose(t)
    if not(-5.2<x<-1.2 and abs(np.arctan2(np.sin(h),np.cos(h)))<0.35): continue
    z=rec.depth[i].astype(np.float32)*0.001; ok=(z>0.2)&(z<3.0); p=rec.rays*z[...,None]+rec.cam_t
    r=np.hypot(p[...,0],p[...,1]); c,s=np.cos(h),np.sin(h); wx=x+c*p[...,0]-s*p[...,1]; wy=y+s*p[...,0]+c*p[...,1]
    m=ok&(np.abs(p[...,1])<0.45)&(np.abs(p[...,2])<0.12)&(r>1.4)&(r<2.8)&(wx>-2.0)&(wx<-1.5)&(wy<1.5)
    if m.sum()>20: hits.append((i,int(m.sum()),m,x,y))
print('frames',len(hits),'robot x range', min(h[3] for h in hits), max(h[3] for h in hits))
picks=[hits[k] for k in (0,len(hits)//3,2*len(hits)//3,len(hits)-1)]
bags=sorted(glob.glob(str(D.ROOT/rec.meta['bag'])+'/*.db3')); imgs={}
for db in bags:
    c=sqlite3.connect(f'file:{db}?mode=ro&immutable=1',uri=True); tid=[i for i,n in c.execute('select id,name from topics') if n=='/rec/rgb/compressed'][0]
    for recv,d in c.execute('select timestamp,data from messages where topic_id=? order by id',(tid,)):
        mm=deserialize_message(d,CompressedImage); t=mm.header.stamp.sec+mm.header.stamp.nanosec*1e-9
        for h in picks:
            dt=abs(t-rec.frames_t[h[0]])
            if dt<0.3 and (h[0] not in imgs or dt<imgs[h[0]][0]): imgs[h[0]]=(dt,cv2.imdecode(np.frombuffer(bytes(mm.data),np.uint8),1))
tiles=[]
for i,n,m,x,y in picks:
    img=imgs[i][1].copy(); mk=cv2.resize(m.astype(np.uint8),(640,400),interpolation=cv2.INTER_NEAREST)>0
    img[mk]=(255,0,255); cv2.putText(img,f'robot x{x:.2f} y{y:.2f} n={n}',(10,25),0,0.6,(0,0,0),2); tiles.append(img)
cv2.imwrite(str(D.BIG/'cell_x-2_west2.jpg'),np.vstack([np.hstack(tiles[:2]),np.hstack(tiles[2:])]))
