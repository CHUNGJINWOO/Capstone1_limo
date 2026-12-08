# [d49 근거 사본] 높게 나온 원거리 점이 실제 무엇인지 RGB 영상에 다시 투영해 확인한 일회용 스크립트.
# 원리: 지도 좌표 점 → 카메라 광학 좌표 → 핀홀 투영(u=fx*X/Z+cx). 출력 영상에는 사람·학교 공간이 있어 로컬 전용.
import sys, sqlite3, glob, numpy as np, cv2
from pathlib import Path
sys.path.insert(0,'terrain'); import data as D
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
rec=D.Recording('west2')
# 장면 선택: 서쪽에서 동쪽을 보며 x -3.2..-2.4 (아래 통로)
sel=[i for i,t in enumerate(rec.frames_t) if (lambda m:-3.3<m[0]<-2.6 and m[1]<1.5 and abs(np.arctan2(np.sin(m[2]),np.cos(m[2])))<0.25)(rec.map_pose(t))]
print(len(sel))
picks=[sel[len(sel)//5], sel[len(sel)//2], sel[4*len(sel)//5]]
bags=sorted(glob.glob(str(D.ROOT/rec.meta['bag'])+'/*.db3'))
imgs={}
for db in bags:
    c=sqlite3.connect(f'file:{db}?mode=ro&immutable=1',uri=True); tid=[i for i,n in c.execute('select id,name from topics') if n=='/rec/rgb/compressed'][0]
    for recv,d in c.execute('select timestamp,data from messages where topic_id=? order by id',(tid,)):
        m=deserialize_message(d,CompressedImage); t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        for i in picks:
            dt=abs(t-rec.frames_t[i])
            if dt<0.3 and (i not in imgs or dt<imgs[i][0]): imgs[i]=(dt,cv2.imdecode(np.frombuffer(bytes(m.data),np.uint8),1))
tiles=[]
for i in picks:
    img=imgs[i][1].copy(); z=rec.depth[i].astype(np.float32)*0.001
    ok=(z>0.2)&(z<3.0); p=rec.rays*z[...,None]+rec.cam_t
    hgt=p[...,2]; r=np.hypot(p[...,0],p[...,1])
    ov=np.zeros((200,320,3),np.uint8); a=ok&(np.abs(p[...,1])<0.6)
    ov[a&(np.abs(hgt)<=0.025)]=(0,160,0); ov[a&(hgt>0.025)&(hgt<=0.045)]=(0,215,255); ov[a&(hgt>0.045)&(hgt<=0.12)]=(0,0,255); ov[a&(hgt<-0.025)&(hgt>-0.12)]=(255,0,0)
    ov=cv2.resize(ov,(640,400),interpolation=cv2.INTER_NEAREST); m=ov.any(-1)
    img2=img.copy(); img2[m]=(0.5*img[m]+0.5*ov[m]).astype(np.uint8)
    mp=rec.map_pose(rec.frames_t[i]); cv2.putText(img2,f'map x{mp[0]:.2f} y{mp[1]:.2f}',(10,25),0,0.7,(0,0,0),2)
    # 거리 눈금(바닥 z=0, 정면)
    for rr in (1.0,1.5,2.0):
        q=np.array([rr,0,0])-rec.cam_t; o=q@rec.cam_R
        u=int(o[0]/o[2]*rec.fx+rec.cx); v=int(o[1]/o[2]*rec.fy+rec.cy)
        if 0<=v<400: cv2.line(img2,(u-60,v),(u+60,v),(255,255,255),1); cv2.putText(img2,f'{rr}m',(u+65,v+4),0,0.45,(255,255,255),1)
    tiles.append(np.hstack([img,img2]))
cv2.imwrite(str(D.BIG/'band_overlay_west2.jpg'),np.vstack(tiles))
