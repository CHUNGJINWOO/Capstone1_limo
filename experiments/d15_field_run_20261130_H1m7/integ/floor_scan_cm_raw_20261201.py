# 읽기 전용: 기록의 /scan 끝점이 local costmap에서 장애물 칸인지, TF 높이와 함께 확인한다.
import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
b=sys.argv[1]
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=b,storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
ty={t.name:t.type for t in r.get_all_topics_and_types()}
cm=[n for n in ty if n.endswith('costmap/costmap')]
print(b.split('/')[-2][:60]); print(' costmaps',cm)
tf={};scan=None;res={n:[0,0,0] for n in cm};k=0
def Q(t,q):
    return (t.x,t.y,t.z,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
def comp(a,c):
    x,y,z,yw=a; return (x+math.cos(yw)*c[0]-math.sin(yw)*c[1], y+math.sin(yw)*c[0]+math.cos(yw)*c[1], z+c[2], yw+c[3])
def look(f,child):
    chain=[];c=child
    while c!=f:
        if c not in tf: return None
        p,t=tf[c];chain.append(t);c=p
    m=(0,0,0,0)
    for t in reversed(chain): m=comp(m,t)
    return m
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf','/tf_static','/scan']+cm))
while r.has_next():
    n,d,ts=r.read_next(); m=deserialize_message(d,get_message(ty[n]))
    if n in('/tf','/tf_static'):
        for x in m.transforms: tf[x.child_frame_id]=(x.header.frame_id,Q(x.transform.translation,x.transform.rotation))
    elif n=='/scan': scan=m
    elif scan is not None:
        k+=1
        if k%5: continue
        L=look(m.header.frame_id,scan.header.frame_id)
        if L is None: continue
        rr=np.array(scan.ranges);a=scan.angle_min+np.arange(len(rr))*scan.angle_increment
        ok=np.isfinite(rr)&(rr>0.3)&(rr<1.8)
        px=L[0]+rr[ok]*np.cos(a[ok]+L[3]);py=L[1]+rr[ok]*np.sin(a[ok]+L[3])
        i=((px-m.info.origin.position.x)/m.info.resolution).astype(int);j=((py-m.info.origin.position.y)/m.info.resolution).astype(int)
        g=np.array(m.data,dtype=np.int16).reshape(m.info.height,m.info.width)
        inb=(i>=1)&(j>=1)&(i<m.info.width-1)&(j<m.info.height-1)
        hit=[g[jj-1:jj+2,ii-1:ii+2].max()>=99 for ii,jj in zip(i[inb],j[inb])]
        res[n][0]+=len(hit);res[n][1]+=int(sum(hit));res[n][2]+=1
base={c:(tf[c][0],round(tf[c][1][2],3)) for c in tf if c in('base_link','laser_link','camera_link','laser_frame')}
print(' scan frame',scan.header.frame_id if scan else None,' tf(parent,z)',base)
z=look('base_footprint',scan.header.frame_id) if scan else None
print(' scan z in base_footprint', None if z is None else round(z[2],3))
for n,(tot,h,c) in res.items(): print(' %s samples=%d scan_points=%d lethal_or_inscribed_near=%.1f%%'%(n,c,tot,100*h/max(tot,1)))
