#!/usr/bin/env python3
"""[격리 시험 전용] 가벼운 2D 모의 환경(실차·Gazebo 아님). 레이캐스트·방 모양은 d26 tests/vnet/mock_edge.py에서 가져왔다.

학습 메모: /cmd_vel_locked(모터에 닿지 않는 최종 출력)를 '모형 바퀴'에 넣어 자세를 적분하고, 그 자세에서 /scan·/odom·/imu·
Depth 점(낮은 장애물 흉내)을 만든다. TF odom->base_footprint는 내지 않는다(EKF가 낸다). 제어 파일 <폴더>/drop_<이름> 이 있으면 그 센서를 끊는다.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from tf2_ros import StaticTransformBroadcaster


def box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


SEGMENTS = box(0.0, 0.0, 6.0, 5.0) + box(2.6, 2.2, 3.2, 2.8) + box(4.6, 0.8, 5.0, 1.6) + [((3.8, 5.0), (3.8, 3.6))]
LOW = box(1.9, 1.5, 2.15, 1.75) + box(1.2, 2.8, 1.45, 3.05)       # 높이 8 cm: LiDAR(약 12.6 cm)는 못 보고 Depth만 본다
LOW_H = 0.08
# [Claude-06 12-03] 위치 모호성 시험용 방. WORLD=A(비대칭, 원본)|SYM(180° 대칭: 같은 스캔이 두 곳)|COR(긴 평행 복도)
import os
WORLD = os.environ.get('WORLD', 'A')
BOUNDS, START = (6.0, 5.0), (1.0, 1.0, 0.3)
if WORLD == 'SYM':
    SEGMENTS = box(0.0, 0.0, 6.0, 4.0) + box(1.0, 2.7, 1.8, 3.3) + box(4.2, 0.7, 5.0, 1.3) + box(2.4, 0.0, 2.7, 0.7) + box(3.3, 3.3, 3.6, 4.0)
    LOW, BOUNDS, START = box(90.0, 90.0, 90.1, 90.1), (6.0, 4.0), (1.5, 1.2, 0.3)
elif WORLD == 'COR':
    SEGMENTS = box(0.0, 0.0, 30.0, 1.8)
    LOW, BOUNDS, START = box(90.0, 90.0, 90.1, 90.1), (30.0, 1.8), (14.0, 0.9, 0.0)
CAM_X, CAM_Z, PITCH = 0.084, 0.192, 0.044                          # base_footprint 기준(TF 후보)
W, H, FX = 320, 200, 227.0
RADIUS = 0.16
LASER_X = 0.103


def raycast(x, y, angles, segments=None):
    segs = np.array(segments or SEGMENTS, dtype=float)
    p, r = segs[:, 0], segs[:, 1] - segs[:, 0]
    d = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    denom = d[:, None, 0] * r[None, :, 1] - d[:, None, 1] * r[None, :, 0]
    qp = p[None, :, :] - np.array([x, y])
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (qp[..., 0] * r[None, :, 1] - qp[..., 1] * r[None, :, 0]) / denom
        u = (qp[..., 0] * d[:, None, 1] - qp[..., 1] * d[:, None, 0]) / denom
    t = np.where((np.abs(denom) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    return t.min(axis=1)


def clearance(x, y, segments=None):
    best = 1e9
    for (ax, ay), (bx, by) in (segments or SEGMENTS):
        vx, vy = bx - ax, by - ay
        k = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / (vx * vx + vy * vy)))
        best = min(best, math.hypot(x - ax - k * vx, y - ay - k * vy))
    return best


from std_msgs.msg import String


class World(Node):
    def __init__(self, out):
        super().__init__('mock_world')
        self.out = Path(out)
        self.x, self.y, self.th = START
        self.ox = self.oy = self.oth = 0.0
        self.v = self.w = 0.0
        self.cmd_t, self.last = 0.0, time.monotonic()
        self.rng = np.random.default_rng(3)
        self.log = open(self.out / 'world.csv', 'x')
        self.odom = self.create_publisher(Odometry, '/odom', 20)
        self.imu = self.create_publisher(Imu, '/imu', 50)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.img_pub = self.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data)
        st = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'base_link', 'laser_link'
        t.transform.translation.x, t.transform.translation.z, t.transform.rotation.w = LASER_X, -0.034, 1.0
        o = TransformStamped()
        o.header.stamp = t.header.stamp
        o.header.frame_id, o.child_frame_id = 'camera_link', 'camera_depth_optical_frame'
        o.transform.rotation.x, o.transform.rotation.y, o.transform.rotation.z, o.transform.rotation.w = -0.5, 0.5, -0.5, 0.5
        st.sendTransform([t, o])
        self._st = st
        self.create_subscription(Twist, '/cmd_vel_locked', self.on_cmd, 20)
        self.create_timer(0.02, self.step)
        self.base_pub = self.create_publisher(String, '/limo_base/state', 10)      # 보호 모드 드라이버의 상태 알림(모형)
        self.create_timer(0.2, self.base_state)
        self.create_timer(0.1, self.scan)
        self.create_timer(0.125, self.depth)

    def base_state(self):
        if self.dropped('base_state'):
            return
        f = self.out / 'base_state'
        try:
            text = f.read_text().strip() or 'OK'
        except OSError:
            text = 'OK'
        self.base_pub.publish(String(data=text))

    def dropped(self, name):
        return (self.out / ('drop_' + name)).exists()

    def on_cmd(self, m):
        self.v, self.w, self.cmd_t = m.linear.x, m.angular.z, time.monotonic()

    def step(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        jump = self.out / 'teleport'          # 사람이 로봇을 들어 옮긴 상황: odom은 모른다
        if jump.exists():
            try:
                x, y, th = (float(v) for v in jump.read_text().split()); self.x, self.y, self.th = x, y, th; jump.unlink()
            except (ValueError, OSError):
                pass
        v, w = (self.v, self.w) if now - self.cmd_t < 0.3 else (0.0, 0.0)
        nx, ny = self.x + v * math.cos(self.th) * dt, self.y + v * math.sin(self.th) * dt
        low_hit = clearance(nx, ny, LOW) < RADIUS
        if v and (clearance(nx, ny) < RADIUS or low_hit):
            self.log.write(f'{time.time():.3f},{"LOW_COLLISION" if low_hit else "COLLISION"},{nx:.3f},{ny:.3f}\n')
            v, nx, ny = 0.0, self.x, self.y
        self.x, self.y, self.th = nx, ny, self.th + w * dt
        self.ox += v * math.cos(self.oth) * dt
        self.oy += v * math.sin(self.oth) * dt
        self.oth += w * dt
        stamp = self.get_clock().now().to_msg()
        if not self.dropped('odom'):
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
            o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.oth / 2), math.cos(self.oth / 2)
            o.twist.twist.linear.x, o.twist.twist.angular.z = v + float(self.rng.normal(0, 0.002)) * (v != 0), w
            o.twist.covariance[0] = o.twist.covariance[7] = o.twist.covariance[35] = 0.01
            self.odom.publish(o)
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp, 'base_footprint'
        m.orientation.z, m.orientation.w = math.sin(self.oth / 2), math.cos(self.oth / 2)
        m.angular_velocity.z = w + float(self.rng.normal(0, 0.003))
        m.angular_velocity_covariance[8] = 0.001
        self.imu.publish(m)
        if int(now * 50) % 5 == 0:
            self.log.write(f'{time.time():.3f},POSE,{self.x:.3f},{self.y:.3f},{self.th:.3f}\n')
            self.log.flush()

    def rays(self, n, half):
        inc = 2 * half / (n - 1)
        ang = -half + inc * np.arange(n)
        lx, ly = self.x + LASER_X * math.cos(self.th), self.y + LASER_X * math.sin(self.th)
        return ang, inc, raycast(lx, ly, ang + self.th) + self.rng.normal(0.0, 0.004, n)

    def scan(self):
        if self.dropped('scan'):
            return
        ang, inc, r = self.rays(244, math.radians(110))
        m = LaserScan()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'laser_link'
        m.angle_min, m.angle_max, m.angle_increment = float(ang[0]), float(ang[-1]), float(inc)
        m.range_min, m.range_max, m.scan_time = 0.1, 10.0, 0.1
        m.ranges = [float(v) if v < 10.0 else float('inf') for v in r]
        self.scan_pub.publish(m)

    def depth(self):
        """핀홀 깊이 영상(16UC1)을 만든다: 바닥, 벽(높이 1 m), 낮은 상자(8 cm). Projector가 쓰는 TF 후보와 같은 자세로 그린다."""
        if self.dropped('depth'):
            return
        if not hasattr(self, 'rays_b'):
            u, v = np.meshgrid(np.arange(W), np.arange(H))
            opt = np.stack([(u - W / 2) / FX, (v - H / 2) / FX, np.ones_like(u, float)], -1)
            R = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])               # 광학→본체
            c, s_ = math.cos(PITCH), math.sin(PITCH)
            self.rays_b = opt @ (np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]]) @ R).T
        d = self.rays_b
        horiz = np.hypot(d[..., 0], d[..., 1])
        az = np.arctan2(d[0, :, 1], d[0, :, 0])
        cx, cy = self.x + CAM_X * math.cos(self.th), self.y + CAM_X * math.sin(self.th)
        with np.errstate(divide='ignore', invalid='ignore'):
            floor = np.where(d[..., 2] < -1e-6, -CAM_Z / d[..., 2], np.inf)
            depth = floor
            for segs, top in ((SEGMENTS, 1.0), (LOW, LOW_H)):
                r = raycast(cx, cy, az + self.th, segs)
                t = r[None, :] / horiz
                z = CAM_Z + t * d[..., 2]
                depth = np.where((z >= 0) & (z <= top) & (t < depth), t, depth)
        mm = np.where(np.isfinite(depth) & (depth > 0.2) & (depth < 4.0), depth * 1000.0, 0).astype(np.uint16)
        stamp = self.get_clock().now().to_msg()
        info = CameraInfo()
        info.header.stamp, info.header.frame_id, info.width, info.height = stamp, 'camera_depth_optical_frame', W, H
        info.k = [FX, 0.0, W / 2, 0.0, FX, H / 2, 0.0, 0.0, 1.0]
        self.info_pub.publish(info)
        m = Image()
        m.header.stamp, m.header.frame_id = stamp, 'camera_depth_optical_frame'
        m.height, m.width, m.encoding, m.step = H, W, '16UC1', W * 2
        m.data = mm.tobytes()
        self.img_pub.publish(m)


def main():
    rclpy.init()
    node = World(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
