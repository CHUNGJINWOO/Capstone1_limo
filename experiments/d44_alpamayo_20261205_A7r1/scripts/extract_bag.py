#!/usr/bin/env python3
"""[d44] 12-04 실차 rosbag(읽기 전용)에서 시각화·Nav2 비교에 필요한 값만 뽑아 JSON으로 저장한다.

시스템 역할: 모델 실행 환경(Python 3.12)에는 ROS를 넣지 않는다. 그래서 ROS 2 Humble의 Python 3.10에서
CDR 메시지를 풀어 단순 JSON으로 넘기는 중간 단계다. 원본 bag은 SQLite 읽기 전용(mode=ro)으로만 연다.

시각: bag의 receipt 시각과 영상 frames.csv의 wall_epoch는 둘 다 LIMO 시계이므로 오프셋 보정 없이 맞춘다.
      (센서 노출 시각이 아니라 기록기가 받은 시각이다.)
좌표: odom/map 평면의 x, y[m], yaw[rad, 반시계 +].

사용: (ROS를 source한 셸) python3 -s extract_bag.py <bag_0.db3> <out.json>
"""
import json
import math
import sqlite3
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WANT = ('/odom', '/odometry/filtered', '/plan', '/tf', '/tf_static', '/cmd_vel_nav',
        '/cmd_vel_smoothed', '/rosout', '/navigate_to_pose/_action/status', '/safety/status', '/scan')


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def main(db, out):
    con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    topics = {i: (n, t) for i, n, t in con.execute('select id,name,type from topics')}
    ids = [i for i, (n, _) in topics.items() if n in WANT]
    res = {'bag': db, 'odom': [], 'ekf': [], 'plan': [], 'tf': [], 'tf_static': [],
           'cmd_nav': [], 'cmd_smoothed': [], 'rosout': [], 'goal_status': [], 'safety': [], 'scan': []}
    cur = con.execute(f'select topic_id,timestamp,data from messages where topic_id in ({",".join("?" * len(ids))}) '
                      'order by timestamp', ids)
    types = {}
    last_safety = None
    for tid, ts, data in cur:
        name, tname = topics[tid]
        cls = types.get(tname) or types.setdefault(tname, get_message(tname))
        m = deserialize_message(data, cls)
        t = round(ts * 1e-9, 4)
        if name in ('/odom', '/odometry/filtered'):
            p, tw = m.pose.pose, m.twist.twist
            res['odom' if name == '/odom' else 'ekf'].append(
                [t, p.position.x, p.position.y, yaw(p.orientation), tw.linear.x, tw.angular.z,
                 m.header.frame_id, m.child_frame_id])
        elif name == '/plan':
            res['plan'].append({'t': t, 'stamp': stamp(m.header), 'frame': m.header.frame_id,
                                'poses': [[p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation)] for p in m.poses]})
        elif name in ('/tf', '/tf_static'):
            for tr in m.transforms:
                v, q = tr.transform.translation, tr.transform.rotation
                row = [t, stamp(tr.header), tr.header.frame_id, tr.child_frame_id, v.x, v.y, v.z, q.x, q.y, q.z, q.w]
                res[name[1:]].append(row)
        elif name in ('/cmd_vel_nav', '/cmd_vel_smoothed'):
            res['cmd_nav' if name == '/cmd_vel_nav' else 'cmd_smoothed'].append([t, m.linear.x, m.angular.z])
        elif name == '/rosout':
            if m.level >= 30 or any(k in m.msg for k in ('goal', 'Goal', 'PolygonStop', 'spin', 'Spin', 'backup')):
                res['rosout'].append([t, m.level, m.name, m.msg])
        elif name == '/navigate_to_pose/_action/status':
            res['goal_status'].append([t, [[bytes(s.goal_info.goal_id.uuid).hex(), s.status] for s in m.status_list]])
        elif name == '/scan':
            res['scan'].append([t, stamp(m.header), m.header.frame_id, m.angle_min, m.angle_increment,
                                [round(r, 3) if math.isfinite(r) and m.range_min <= r <= m.range_max else None for r in m.ranges]])
        elif name == '/safety/status':
            s = m.data if hasattr(m, 'data') else str(m)
            if s != last_safety and (not res['safety'] or t - res['safety'][-1][0] > 1.0):
                res['safety'].append([t, s[:300]])
                last_safety = s
    with open(out, 'w') as f:
        json.dump(res, f)
    print({k: len(v) for k, v in res.items() if isinstance(v, list)})


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
