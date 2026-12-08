# [d49 근거 사본] 18:39 서→동 실패 bag 에서 4.5 cm 미만 낮은 점이 지도 x 어디에 몰리는지 본다.
# 원리: base 좌표 점을 TF(map→odom→base)로 지도 좌표에 옮겨 x 분포·높이 중앙값을 센다. raw(보정 전)와 lv(IMU 수평 보정)를 비교한다.
# 당시 일회용 스크립트를 그대로 보존(저장소 루트에서 실행, 영상 겹침 출력은 로컬 전용).
import math, sqlite3, datetime, numpy as np
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
yaw=lambda q: math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
db='local_data/field_video/field1205_eod/limo/capstone_rec/out/field1205_b10_bag_183622/bag/bag_0.db3'
a,b=datetime.datetime(2026,12,5,18,39,26).timestamp(),datetime.datetime(2026,12,5,18,44,20).timestamp()
c=sqlite3.connect(f'file:{db}?mode=ro&immutable=1',uri=True); ids={i:n for i,n in c.execute('select id,name from topics')}
mo=pose=None; out={'raw':[],'lv':[]}; k={'raw':0,'lv':0}
try:
  for tid,t,d in c.execute('select topic_id,timestamp,data from messages order by id'):
    t*=1e-9; n=ids[tid]
    if t>b: break
    if n=='/tf':
        for tr in deserialize_message(d,TFMessage).transforms:
            v=(tr.transform.translation.x,tr.transform.translation.y,yaw(tr.transform.rotation))
            if tr.header.frame_id=='map': mo=v
            elif tr.header.frame_id=='odom' and mo:
                cs,sn=math.cos(mo[2]),math.sin(mo[2]); pose=(mo[0]+cs*v[0]-sn*v[1],mo[1]+sn*v[0]+cs*v[1],mo[2]+v[2])
        continue
    key={'/depth_obstacles/points':'raw','/depth_obstacles/points_leveled':'lv'}.get(n)
    if not key or t<a or not pose: continue
    x,y,h=pose
    if not (x<-1.1 and abs(math.remainder(h,2*math.pi))<0.9): continue   # 서쪽(낮은 쪽)에서 동쪽을 보는 장면만
    k[key]+=1
    p=point_cloud2.read_points_numpy(deserialize_message(d,PointCloud2),field_names=('x','y','z'))
    if not len(p): continue
    cs,sn=math.cos(h),math.sin(h); u=x+cs*p[:,0]-sn*p[:,1]; w=y+sn*p[:,0]+cs*p[:,1]
    out[key]+=list(zip(u,w,p[:,2],np.hypot(p[:,0],p[:,1])))
except sqlite3.DatabaseError as e: print('db',e)
print('서쪽에서 동쪽을 본 메시지',k)
for key,rows in out.items():
    P=np.array(rows); P=P[(P[:,1]>-0.5)&(P[:,1]<4.5)&(P[:,2]<0.045)]
    h,e=np.histogram(P[:,0],bins=np.arange(-2.0,0.31,0.1))
    print(key,'낮은 점(<4.5cm) %d개의 지도 x 분포:'%len(P))
    for lo,n in zip(e[:-1],h):
        s=(P[:,0]>=lo)&(P[:,0]<lo+0.1)
        print('  x %.1f %6d'%(lo,n), 'z중앙 %.1fmm 거리중앙 %.2fm'%(1000*np.median(P[s,2]),np.median(P[s,3])) if n>30 else '')

# 서쪽에서 동쪽을 보는 대표 시각 추출
c=sqlite3.connect(f'file:{db}?mode=ro&immutable=1',uri=True)
mo=None; sel=[]
for tid,t,d in c.execute('select topic_id,timestamp,data from messages where topic_id=? order by id',(next(i for i,n in ids.items() if n=='/tf'),)):
    t*=1e-9
    if t>b: break
    for tr in deserialize_message(d,TFMessage).transforms:
        v=(tr.transform.translation.x,tr.transform.translation.y,yaw(tr.transform.rotation))
        if tr.header.frame_id=='map': mo=v
        elif tr.header.frame_id=='odom' and mo and t>a:
            cs,sn=math.cos(mo[2]),math.sin(mo[2]); x,y,h=mo[0]+cs*v[0]-sn*v[1],mo[1]+sn*v[0]+cs*v[1],math.remainder(mo[2]+v[2],2*math.pi)
            if -2.2<x<-1.4 and abs(h)<0.5 and (not sel or t-sel[-1][0]>15): sel.append((t,x,y,h))
import csv, cv2, glob
rows=[]
for f in sorted(glob.glob('local_data/field_video/field1205_eod/limo/capstone_rec/out/field1205_b10_183638/seg*.frames.csv')):
    for r in csv.DictReader(open(f)): rows.append((float(r['wall_epoch']),f.replace('.frames.csv','.mjpeg'),int(r['offset']),int(r['bytes'])))
import bisect
ts=[r[0] for r in rows]
def img_at(t):
    r=rows[bisect.bisect_left(ts,t)]; fh=open(r[1],'rb'); fh.seek(r[2]); return cv2.imdecode(np.frombuffer(fh.read(r[3]),np.uint8),1)
tiles=[]
for t,x,y,h in sel[:4]:
    im=cv2.resize(img_at(t),(640,360)); cv2.putText(im,f'{datetime.datetime.fromtimestamp(t):%H:%M:%S} x{x:.2f} y{y:.2f} hdg{math.degrees(h):.0f}',(8,24),0,0.6,(0,0,255),2); tiles.append(im)
for s in ('18:38:08','18:38:11'):
    t=datetime.datetime.strptime('2026-12-05 '+s,'%Y-%m-%d %H:%M:%S').timestamp(); im=cv2.resize(img_at(t),(640,360)); cv2.putText(im,s+' before descend (going W)',(8,24),0,0.6,(0,0,255),2); tiles.append(im)
while len(tiles)%2: tiles.append(np.zeros((360,640,3),np.uint8))
cv2.imwrite('local_data/d49_terrain_nav_T7n2/step_views_b10.jpg',np.vstack([np.hstack(tiles[i:i+2]) for i in range(0,len(tiles),2)]))
print([(datetime.datetime.fromtimestamp(s[0]).strftime('%H:%M:%S'),round(s[1],2),round(s[2],2)) for s in sel])
