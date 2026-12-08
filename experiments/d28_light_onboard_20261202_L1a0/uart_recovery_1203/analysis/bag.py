import sqlite3,sys,time,math,bisect
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
db=sqlite3.connect('file:'+sys.argv[1]+'?mode=ro',uri=True)
T={r[1]:(r[0],get_message(r[2])) for r in db.execute('select id,name,type from topics')}
def rd(n):
    i,c=T[n]
    for t,d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(i,)):
        yield t/1e9,deserialize_message(d,c)
f=lambda t:time.strftime('%H:%M:%S',time.localtime(t))+'.%d'%(t*10%10)
# 데이터 공백
for n in ('/odom','/imu','/limo_status','/odometry/filtered','/localization/odom_gated','/scan'):
    p=None;gaps=[]
    for t,m in rd(n):
        if p and t-p>0.5: gaps.append((f(p),round(t-p,1)))
        p=t
    print(n,'gaps>0.5s',len(gaps),gaps[:14])
