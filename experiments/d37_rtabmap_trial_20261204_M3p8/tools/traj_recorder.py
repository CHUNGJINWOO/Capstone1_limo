#!/usr/bin/env python3
"""재생 중 궤적을 TUM 형식(시각 x y z qx qy qz qw)으로 새 폴더에 적는다. 사용: traj_recorder.py <새 폴더> <기록 odom 토픽>

학습 메모
  * odom.tum  = 입력 odom(EKF 후보) 또는 RGB-D odom(VO 후보, /rtabmap/vo_odom) 의 자세
  * map.tum   = TF 로 본 map→base_footprint, 즉 RTAB-Map 이 보정한 자세(지도가 갱신될 때 튈 수 있다)
  * 받은 것이 없으면 파일에 줄이 없고 counts.json 에 0 이 남는다. 0 을 성공으로 보지 않는다.
"""
import json
import os
import sys
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def line(f, stamp, p, q):
    f.write('%.6f %.5f %.5f %.5f %.6f %.6f %.6f %.6f\n' % (stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w))


def save_grid(out, m):
    w, h, res, o = m.info.width, m.info.height, m.info.resolution, m.info.origin.position
    px = bytearray(w * h)
    for r in range(h):
        for c in range(w):
            v = m.data[(h - 1 - r) * w + c]
            px[r * w + c] = 205 if v < 0 else 0 if v >= 65 else 254 if v <= 25 else 205
    (out / 'grid.pgm').write_bytes(b'P5\n%d %d\n255\n' % (w, h) + bytes(px))
    (out / 'grid.yaml').write_text('image: grid.pgm\nresolution: %f\norigin: [%f, %f, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n' % (res, o.x, o.y))


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True)
    rclpy.init()
    node = rclpy.create_node('traj_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
    topic = '/rtabmap/vo_odom' if os.environ.get('ODOM') == 'vo' else sys.argv[2]
    count = {'odom': 0, 'map': 0, 'odom_lost': 0, 'odom_topic': topic}
    files = {k: open(out / (k + '.tum'), 'w', buffering=1) for k in ('odom', 'map')}
    last = {'odom': 0.0, 'map': 0.0}

    def on_odom(m):
        s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        if q.x == q.y == q.z == q.w == 0.0:             # rtabmap_odom 은 추적을 잃으면 0 자세를 낸다
            count['odom_lost'] += 1
            return
        if s > last['odom']:
            line(files['odom'], s, p, q)
            count['odom'] += 1
            last['odom'] = s

    node.create_subscription(Odometry, topic, on_odom, qos_profile_sensor_data)
    buf = Buffer()
    TransformListener(buf, node)

    def on_map():
        try:
            t = buf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return
        s = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        if s > last['map']:
            line(files['map'], s, t.transform.translation, t.transform.rotation)
            count['map'] += 1
            last['map'] = s

    node.create_timer(0.1, on_map)
    # rtabmap 은 구독자가 있을 때만 점유격자를 만든다 → 재생 동안 구독해 마지막 것을 grid.pgm/yaml 로 남긴다
    grid = []
    node.create_subscription(OccupancyGrid, '/rtabmap/map', grid.append,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        count['grid_msgs'] = len(grid)
        if grid:
            save_grid(out, grid[-1])
            count['grid'] = [grid[-1].info.width, grid[-1].info.height, sum(v == 0 for v in grid[-1].data), sum(v > 50 for v in grid[-1].data)]
        (out / 'counts.json').write_text(json.dumps(count))
        print(json.dumps(count))


if __name__ == '__main__':
    main()
