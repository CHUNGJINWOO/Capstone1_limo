#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 지도 저장·복구 도구의 정지 판정(map_field_restore.still_pose)이 정지한 실차 기록에서 얼마나 성립하는지 계산.

ROS 노드·DDS를 만들지 않는다(메시지 역직렬화만). bag은 읽기 전용으로 연다.
판정식은 도구와 같다: 2 s 간격의 **처음과 끝** 자세 비교, 이동 ≤ 0.02 m 그리고 방향 변화 ≤ 1°.
  (창 안의 왕복은 보지 못한다.)
입력 두 종류
  map  : /tf의 map→odom ∘ odom→base_footprint (도구가 실제로 보는 좌표). 11-19 실차 맵핑 기록.
  odom : /odom_nav2 자세만. 11-30 기록에는 map→odom이 없어 SLAM 보정의 흔들림은 포함되지 않는다.
단위: 위치 [m], 방향 [deg], 시간 [s].
사용: source /opt/ros/humble/setup.bash; python3 -B save_tool_still_window.py <local_data/raw_results/limo_runs>
"""
import bisect
import glob
import math
import sqlite3
import sys

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

XY, YAW_DEG, WIN, STEP = 0.02, 1.0, int(2e9), int(1e9)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(db, topic, typ):
    c = sqlite3.connect('file:%s?mode=ro' % db, uri=True)
    ids = dict(c.execute('select name,id from topics').fetchall())
    if topic not in ids:
        return []
    q = 'select timestamp,data from messages where topic_id=? order by timestamp'
    return [(ts, deserialize_message(b, typ)) for ts, b in c.execute(q, (ids[topic],))]


def map_poses(db):
    m2o, out = None, []
    for ts, msg in read(db, '/tf', TFMessage):
        for tr in msg.transforms:
            key = (tr.header.frame_id, tr.child_frame_id)
            v = (tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation))
            if key == ('map', 'odom'):
                m2o = v
            elif key == ('odom', 'base_footprint') and m2o:
                ax, ay, aa = m2o
                out.append((ts, ax + math.cos(aa) * v[0] - math.sin(aa) * v[1],
                            ay + math.sin(aa) * v[0] + math.cos(aa) * v[1], aa + v[2]))
    return out


def odom_poses(db):
    return [(ts, m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))
            for ts, m in read(db, '/odom_nav2', Odometry)]


def nonzero_commands(db, topic):
    msgs = read(db, topic, Twist)
    return len(msgs), [ts for ts, m in msgs if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3]


def windows(poses, nonzero):
    """1 s 간격으로 2 s 창. 창과 직전 1 s에 0이 아닌 명령이 있으면 뺀다."""
    times = [p[0] for p in poses]
    total = over = 0
    max_xy = max_yaw = 0.0
    t = times[0]
    while t + WIN < times[-1]:
        a, z, t = t, t + WIN, t + STEP
        if bisect.bisect_left(nonzero, a - STEP) != bisect.bisect_right(nonzero, z):
            continue
        i, j = bisect.bisect_left(times, a), bisect.bisect_right(times, z) - 1
        if j <= i:
            continue
        d = math.hypot(poses[j][1] - poses[i][1], poses[j][2] - poses[i][2])
        dy = abs(math.degrees(math.atan2(math.sin(poses[j][3] - poses[i][3]), math.cos(poses[j][3] - poses[i][3]))))
        total += 1
        over += d > XY or dy > YAW_DEG
        max_xy, max_yaw = max(max_xy, d), max(max_yaw, dy)
    return total, over, max_xy, max_yaw


def main():
    root = sys.argv[1]
    runs = [('11-19 depth', '20261119_auto_map_depth/rosbag/*.db3', 'map', '/cmd_vel'),
            ('11-19 full', '20261119_auto_map_full/rosbag/limo_run_bag_0.db3', 'map', '/cmd_vel'),
            ('11-19 resumed', '20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3', 'map', '/cmd_vel')]
    for n in ('f5_190834', 'f5_180732', 'f5_180325'):
        runs.append(('11-30 ' + n, '20261130_field_192001/data/%s/run/edge_bag/edge_bag_0.db3' % n, 'odom', '/cmd_vel_locked'))
    for label, pattern, kind, cmd_topic in runs:
        found = glob.glob('%s/%s' % (root, pattern))
        if not found:
            print('%s: 기록 없음(계산하지 않음)' % label)
            continue
        db = found[0]
        poses = (map_poses if kind == 'map' else odom_poses)(db)
        n_cmd, nz = nonzero_commands(db, cmd_topic)
        if not poses or not n_cmd:
            print('%s: 자세 %d개·명령 %d개 → 판정 불가' % (label, len(poses), n_cmd))
            continue
        total, over, xy, dy = windows(poses, nz)
        print('%s | 좌표 %s | %s %d개 중 비영 %d | 창 %d, 초과 %d (%.1f%% 성립) | 최대 %.3f m, %.2f deg' % (
            label, kind, cmd_topic, n_cmd, len(nz), total, over, 100.0 * (total - over) / total if total else float('nan'), xy, dy))


if __name__ == '__main__':
    main()
