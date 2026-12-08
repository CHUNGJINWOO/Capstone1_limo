# [d49 근거 사본] 수동 주행(manual9)에서 단차를 넘기 전 장면을 확인한 일회용 스크립트.
# 원리: IMU pitch 사건 시각 앞의 프레임을 골라 본다. 영상 출력은 로컬 전용.
import sys,sqlite3,glob,datetime,numpy as np,cv2
sys.path.insert(0,'terrain'); import data as D
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
times=['20:55:42','20:59:37','20:59:40','21:00:03','21:05:30','21:11:05']
want=[datetime.datetime.strptime('2026-12-05 '+s,'%Y-%m-%d %H:%M:%S').timestamp() for s in times]
got={}
base=D.ROOT/'local_data/field_video/field1205_eod/manual3/capstone_rec/out/field1205_manual9/bag'
for db in glob.glob(str(base)+'/*.db3'):
    c=sqlite3.connect(f'file:{db}?mode=ro&immutable=1',uri=True); tid=[i for i,n in c.execute('select id,name from topics') if n=='/rec/rgb/compressed'][0]
    for k,w in enumerate(want):
        row=c.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp limit 1',(tid,int(w*1e9),int((w+1)*1e9))).fetchone()
        if row: got[k]=cv2.imdecode(np.frombuffer(bytes(deserialize_message(row[1],CompressedImage).data),np.uint8),1)
tiles=[]
for k,s in enumerate(times):
    im=got.get(k,np.zeros((400,640,3),np.uint8)); cv2.putText(im,s+(' climb(+28mm)' if s.startswith(('20:59','21:11')) else ' descend'),(8,24),0,0.7,(0,0,255),2); tiles.append(im)
cv2.imwrite(str(D.BIG/'manual9_level_events.jpg'),np.vstack([np.hstack(tiles[i:i+2]) for i in range(0,6,2)]))
