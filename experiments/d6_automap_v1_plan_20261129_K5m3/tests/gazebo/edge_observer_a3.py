"""[Claude-05 A3] Edge 추가 관측(발행 없음): F4 ICP 오도메트리·Nav2용 odom·TF odom→base_footprint·Safety Gate와 무관한 기록.

왜 따로 두나: 기존 edge_observer_secwd.py(f8 사본)는 정답 위치·속도 명령·Safety/Watchdog 상태만 남긴다. A3의 '센서·ICP·TF 정상
동작' 판정에는 오도메트리 값과 TF가 필요하다. 기존 파일은 바꾸지 않고 CSV만 추가한다.
열: lidar_odom.csv·odom_nav2.csv = 벽시각, stamp[s](sim), x[m], y[m], yaw[rad]
    tf_odom.csv = 벽시각, stamp[s], x, y, yaw   (frame odom → child base_footprint 만)
    scan.csv = 벽시각, stamp[s], 빔 수
사용: edge_observer_a3.py <OUT>
"""
import math
import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

OUT = sys.argv[1]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    rclpy.init()
    n = Node('d5_edge_observer_a3')
    f = {k: open(os.path.join(OUT, k + '.csv'), 'a', buffering=1) for k in ('lidar_odom', 'odom_nav2', 'tf_odom', 'scan')}

    def odom(key):
        def cb(m):
            p = m.pose.pose
            f[key].write('%.4f,%.4f,%.4f,%.4f,%.4f\n' % (time.time(), sec(m.header.stamp), p.position.x, p.position.y,
                                                          yaw(p.orientation)))
        return cb

    n.create_subscription(Odometry, '/odometry/lidar_odom', odom('lidar_odom'), 20)
    n.create_subscription(Odometry, '/odom_nav2', odom('odom_nav2'), 20)

    def tf(m):
        for t in m.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint':
                v = t.transform
                f['tf_odom'].write('%.4f,%.4f,%.4f,%.4f,%.4f\n' % (time.time(), sec(t.header.stamp), v.translation.x,
                                                                    v.translation.y, yaw(v.rotation)))

    n.create_subscription(TFMessage, '/tf', tf, 100)
    n.create_subscription(LaserScan, '/scan', lambda m: f['scan'].write('%.4f,%.4f,%d\n' % (time.time(), sec(m.header.stamp), len(m.ranges))),
                          qos_profile_sensor_data)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
