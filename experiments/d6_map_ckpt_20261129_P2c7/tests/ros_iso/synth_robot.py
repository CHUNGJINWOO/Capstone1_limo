"""격리 ROS 시험용 합성 로봇(Gazebo 아님). 2D 벽·상자 월드에서 정해진 경로를 따라 움직이며 센서를 만든다.

왜 Gazebo 대신 합성 입력인가: 이번 승인 범위는 'Gazebo 없는 격리 ROS 시험'이다. 실제 slam_toolbox가 지도를 만들고 pose graph를
직렬화하도록, 물리 엔진 없이 레이 캐스팅으로 LaserScan·오도메트리·TF만 공급한다. 로봇 동역학·미끄러짐·장애물 접촉은 모의하지 않는다.

발행: /scan(360빔, laser_link, 10 Hz), /tf(odom→base_footprint), /tf_static(base_footprint→laser_link),
      /odom_nav2(속도 포함 — 목표 게이트의 정지 판정용), /synth/truth(PoseStamped)
구독: /synth/cmd(String JSON: {"run": bool, "speed": m/s})  — 정해진 경로를 이어서 달릴지만 바꾼다
단위: m, rad, s. 좌표: 월드 = 시작 때의 odom(= SLAM 시작 map). 오도메트리에는 작은 무작위 오차를 더해 SLAM이 보정하게 한다.
"""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LASER_X = 0.103


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


# 24 × 16 m 건물: 외벽, 문이 있는 칸막이 두 개, 서로 다른 크기의 상자(복도 퇴화를 피하는 특징)
SEGMENTS = np.array(box(0, 0, 24, 16)
                    + [(8, 0, 8, 6), (8, 8, 8, 16), (16, 0, 16, 10), (16, 12, 16, 16), (0, 11, 3, 11)]
                    + box(2, 2, 3, 3.5) + box(11, 3, 12.5, 4) + box(13, 12, 14, 14) + box(19, 4, 20, 5.5)
                    + box(21, 12, 22.5, 13) + box(4, 12, 6, 13) + box(10.5, 9, 11, 10) + box(21.8, 7, 22.2, 7.4),
                    dtype=float)
# 벽·상자를 지나지 않는 순환 경로(시작 (1,1))
PATH = [(7, 1), (7, 7), (9, 7), (15, 7), (15, 11), (17, 11), (23, 11), (23, 2), (18, 2), (18, 9), (17, 11), (15, 11),
        (15, 15), (9, 15), (9, 7), (7, 7), (1, 9), (1, 1)]


def raycast(ox, oy, angles):
    """원점에서 각 방향 광선과 모든 선분의 교점 중 가장 가까운 거리(없으면 inf)."""
    d = np.stack([np.cos(angles), np.sin(angles)], axis=1)[:, None, :]          # (N,1,2)
    p0 = SEGMENTS[None, :, 0:2] - np.array([ox, oy])                             # (1,M,2)
    e = SEGMENTS[None, :, 2:4] - SEGMENTS[None, :, 0:2]
    den = d[..., 0] * e[..., 1] - d[..., 1] * e[..., 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (p0[..., 0] * e[..., 1] - p0[..., 1] * e[..., 0]) / den
        u = (p0[..., 0] * d[..., 1] - p0[..., 1] * d[..., 0]) / den
    t = np.where((np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1), t, np.inf)
    return t.min(axis=1)


class Synth(Node):
    def __init__(self):
        super().__init__('synth_robot')
        self.rng = np.random.default_rng(7)
        self.x, self.y, self.th = 1.0, 1.0, 0.0
        self.odom_err = np.zeros(3)
        self.wp = 0
        self.run, self.speed = False, 0.4
        self.angles = -math.pi + np.arange(360) * (2 * math.pi / 360)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, '/odom_nav2', 20)
        self.truth_pub = self.create_publisher(PoseStamped, '/synth/truth', 20)
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        s = TransformStamped()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id, s.child_frame_id = 'base_footprint', 'laser_link'
        s.transform.translation.x, s.transform.translation.z, s.transform.rotation.w = LASER_X, 0.116, 1.0
        self.static.sendTransform(s)
        self.create_subscription(String, '/synth/cmd', self.on_cmd, TL)
        self.dt = 0.1
        self.create_timer(self.dt, self.step)

    def on_cmd(self, m):
        d = json.loads(m.data)
        self.run, self.speed = bool(d.get('run')), float(d.get('speed', self.speed))

    def step(self):
        v = w = 0.0
        if self.run:
            tx, ty = PATH[self.wp]
            dist = math.hypot(tx - self.x, ty - self.y)
            if dist < 0.06:
                self.wp = (self.wp + 1) % len(PATH)
                tx, ty = PATH[self.wp]
                dist = math.hypot(tx - self.x, ty - self.y)
            err = math.atan2(math.sin(math.atan2(ty - self.y, tx - self.x) - self.th),
                             math.cos(math.atan2(ty - self.y, tx - self.x) - self.th))
            if abs(err) > 0.08:                                     # 방향부터 맞춘 뒤 직진(제자리 회전)
                w = math.copysign(min(0.8, abs(err) / self.dt), err)
            else:
                v = min(self.speed, dist / self.dt)
                w = err / self.dt * 0.3
            self.th = math.atan2(math.sin(self.th + w * self.dt), math.cos(self.th + w * self.dt))
            self.x += v * math.cos(self.th) * self.dt
            self.y += v * math.sin(self.th) * self.dt
            self.odom_err += self.rng.normal(0, [0.001, 0.001, 0.0008]) * (1.0 if (v or w) else 0.0)
        now = self.get_clock().now().to_msg()
        ox, oy, oth = self.x + self.odom_err[0], self.y + self.odom_err[1], self.th + self.odom_err[2]
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, 'odom', 'base_footprint'
        t.transform.translation.x, t.transform.translation.y = float(ox), float(oy)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(oth / 2), math.cos(oth / 2)
        self.tf.sendTransform(t)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = float(ox), float(oy)
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = float(v), float(w)
        self.odom_pub.publish(o)
        lx, ly = self.x + LASER_X * math.cos(self.th), self.y + LASER_X * math.sin(self.th)
        r = raycast(lx, ly, self.angles + self.th)
        r = r + self.rng.normal(0, 0.008, r.shape)
        r[(r < 0.1) | (r > 10.0)] = np.inf
        s = LaserScan()
        s.header.stamp, s.header.frame_id = now, 'laser_link'
        s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / 360
        s.angle_max = s.angle_min + 359 * s.angle_increment
        s.range_min, s.range_max, s.scan_time = 0.1, 10.0, self.dt
        s.ranges = [float(x) for x in r]
        self.scan_pub.publish(s)
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = now, 'odom'
        p.pose.position.x, p.pose.position.y = float(self.x), float(self.y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(self.th / 2), math.cos(self.th / 2)
        self.truth_pub.publish(p)


def main():
    rclpy.init()
    node = Synth()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
