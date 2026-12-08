#!/usr/bin/env python3
"""[d56] d53 블록 B bag(읽기 전용)에서 18구간 신호를 CSV 로 뽑는다. ROS 와 capstone_ws 를 source 한 뒤 실행.
학습 메모: bag 은 sqlite3(db3)라 직접 읽고 rclpy 직렬화로 메시지를 푼다. 시각은 LIMO 시계(epoch) 그대로이며 에피소드 파일의 limo_window 와 같은 기준이다.
없는 신호는 CSV 에 만들지 않는다. 사용: blockb_extract.py <bag.db3 폴더> <episodes.jsonl> <새 출력 폴더>"""
import sys, json, sqlite3, csv
from pathlib import Path
import rclpy.serialization as ser
from rosidl_runtime_py.utilities import get_message
bag, epf, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]); out.mkdir(parents=True)
db = sqlite3.connect(f'file:{next(bag.glob("*.db3"))}?mode=ro', uri=True)
tp = {n: (i, t) for i, n, t in db.execute('select id,name,type from topics')}
eps = [json.loads(l) for l in open(epf)]
want = ['/odom', '/odometry/filtered', '/imu', '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_cm', '/cmd_vel_checked', '/safety/status', '/navigate_to_pose/_action/status']
t_lo = min(e['limo_window'][0] for e in eps) - 3; t_hi = max(e['limo_window'][1] for e in eps) + 3
cls = {n: get_message(tp[n][1]) for n in want if n in tp}
rows = {n: [] for n in cls}
counts = {n: 0 for n in tp}
for n, (i, _) in tp.items(): counts[n] = db.execute('select count(*) from messages where topic_id=?', (i,)).fetchone()[0]
for n in cls:
    for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[n][0],)):
        t = ts / 1e9
        if not (t_lo <= t <= t_hi): continue
        m = ser.deserialize_message(data, cls[n])
        if n in ('/odom', '/odometry/filtered'):
            rows[n].append([t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, m.twist.twist.angular.z])
        elif n == '/imu':
            rows[n].append([t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.z])
        elif n.startswith('/cmd_vel'):
            rows[n].append([t, 0, m.linear.x, m.angular.z])
        elif n == '/safety/status':
            d = json.loads(m.data); rows[n].append([t, 0, d.get('state'), d.get('latched'), d.get('vx'), d.get('wz'), d.get('motor_output')])
        else:
            rows[n].append([t, 0, ';'.join(f'{s.goal_info.goal_id.uuid.tobytes().hex()[:8]}:{s.status}' for s in m.status_list)])
hd = {'/odom': 'recv_t,stamp_t,x,y,vx,wz', '/odometry/filtered': 'recv_t,stamp_t,x,y,vx,wz', '/imu': 'recv_t,stamp_t,ax,ay,az,gz', '/safety/status': 'recv_t,_,state,latched,vx,wz,motor_output', '/navigate_to_pose/_action/status': 'recv_t,_,status_list'}
for n, r in rows.items():
    fn = out / (n.strip('/').replace('/', '_') + '.csv')
    with open(fn, 'w', newline='') as f:
        f.write((hd.get(n) or 'recv_t,_,linear_x,angular_z') + '\n'); csv.writer(f).writerows(r)
json.dump({'window': [t_lo, t_hi], 'rows': {n: len(r) for n, r in rows.items()}, 'bag_counts': counts, 'missing_topics': [n for n in want if n not in tp]}, open(out / 'extract_meta.json', 'w'), indent=1)
print({n: len(r) for n, r in rows.items()}, [n for n in want if n not in tp])
