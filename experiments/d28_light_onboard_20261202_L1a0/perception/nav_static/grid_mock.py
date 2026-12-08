#!/usr/bin/env python3
"""[Claude-05 12-02 밤] **모의 전용**: 저장된 점유 지도(PGM+YAML)를 '진짜 방'으로 삼는 2D 로봇 모의(격리 시험용, 실차·Gazebo 아님).
LiDAR(/scan 244빔 ±110°, laser_link), 바퀴 odom(/odom), IMU(/imu), Depth 장애물 생존 신호(빈 /depth_obstacles/points)를 낸다.
/cmd_vel_checked(회전 탈출 필터 출력)를 모형 바퀴에 넣는다. 알려지지 않은 칸·지도 밖은 벽으로 본다. TF odom→base_footprint는 EKF가 낸다.
참값 자세(지도 좌표)는 <out>/world.csv, 접촉(몸체 반경 0.16 m가 벽과 겹침)은 COLLISION 행. 사용: grid_mock.py <map.yaml> <out> <x> <y> <yaw>"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

RADIUS, LASER_X, RANGE_MAX = 0.16, 0.103, 10.0


def load_map(path):
    meta = yaml.safe_load(Path(path).read_text())
    raw = (Path(path).parent / meta['image']).read_bytes()
    parts = raw.split(b'\n', 3)
    w, h = map(int, parts[1].split())
    pix = np.frombuffer(parts[3], np.uint8, count=w * h).reshape(h, w)[::-1]       # y 위로
    occupied = (255 - pix) / 255.0 > meta['occupied_thresh']
    free = (255 - pix) / 255.0 < meta['free_thresh']
    return free, occupied, float(meta['resolution']), meta['origin']


class GridMock(Node):
    def __init__(self, yaml_path, out, x, y, yaw):
        super().__init__('grid_mock')
        self.free, self.occ, self.res, self.origin = load_map(yaml_path)
        self.solid = ~self.free                                        # 미지·점유·밖은 모두 단단함
        self.h, self.w = self.solid.shape
        self.x, self.y, self.th = x, y, yaw
        self.ox = self.oy = self.oth = 0.0
        self.v = self.wz = 0.0
        self.cmd_t, self.last = 0.0, time.monotonic()
        self.rng = np.random.default_rng(7)
        self.log = open(Path(out) / 'world.csv', 'x', buffering=1)
        r = int(math.ceil(RADIUS / self.res))
        jj, ii = np.meshgrid(np.arange(-r, r + 1), np.arange(-r, r + 1), indexing='ij')
        self.disk = [(int(j), int(i)) for j, i in zip(jj.ravel(), ii.ravel()) if math.hypot(i, j) * self.res <= RADIUS]
        self.odom = self.create_publisher(Odometry, '/odom', 20)
        self.imu = self.create_publisher(Imu, '/imu', 50)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.depth_pub = self.create_publisher(PointCloud2, '/depth_obstacles/points', 5)
        self.create_subscription(Twist, '/cmd_vel_checked', self.on_cmd, 20)
        self.create_timer(0.02, self.step)
        self.create_timer(0.1, self.scan)
        self.create_timer(0.125, self.depth)

    def cell(self, px, py):
        return np.floor((py - self.origin[1]) / self.res).astype(int), np.floor((px - self.origin[0]) / self.res).astype(int)

    def solid_at(self, px, py):
        j, i = self.cell(np.asarray(px, float), np.asarray(py, float))
        inside = (j >= 0) & (j < self.h) & (i >= 0) & (i < self.w)
        out = np.ones(np.shape(j), bool)
        out[inside] = self.solid[j[inside], i[inside]]
        return out

    def blocked(self, px, py):
        cj, ci = self.cell(np.array(px), np.array(py))
        return any(self.solid_at(self.origin[0] + (int(ci) + di + 0.5) * self.res, self.origin[1] + (int(cj) + dj + 0.5) * self.res) for dj, di in self.disk)

    def on_cmd(self, m):
        self.v, self.wz, self.cmd_t = m.linear.x, m.angular.z, time.monotonic()

    def step(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        v, w = (self.v, self.wz) if now - self.cmd_t < 0.3 else (0.0, 0.0)
        nx, ny = self.x + v * math.cos(self.th) * dt, self.y + v * math.sin(self.th) * dt
        if v and self.blocked(nx, ny):
            self.log.write(f'{time.time():.3f},COLLISION,{nx:.3f},{ny:.3f}\n')
            v, nx, ny = 0.0, self.x, self.y
        self.x, self.y, self.th = nx, ny, self.th + w * dt
        scale = 1.0 + 0.01                                             # 바퀴 오차: 속도 1 % 과대
        self.ox += v * scale * math.cos(self.oth) * dt
        self.oy += v * scale * math.sin(self.oth) * dt
        self.oth += w * dt
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.oth / 2), math.cos(self.oth / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v * scale + float(self.rng.normal(0, 0.002)) * (v != 0), w
        o.twist.covariance[0] = o.twist.covariance[7] = o.twist.covariance[35] = 0.01
        self.odom.publish(o)
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp, 'base_footprint'
        m.orientation.z, m.orientation.w = math.sin(self.oth / 2), math.cos(self.oth / 2)
        m.angular_velocity.z = w + float(self.rng.normal(0, 0.003))
        m.angular_velocity_covariance[8] = 0.001
        self.imu.publish(m)
        if int(now * 50) % 5 == 0:
            self.log.write(f'{time.time():.3f},POSE,{self.x:.3f},{self.y:.3f},{self.th:.3f},{v:.3f},{w:.3f}\n')

    def scan(self):
        n, half = 244, math.radians(110)
        ang = -half + 2 * half / (n - 1) * np.arange(n)
        lx, ly = self.x + LASER_X * math.cos(self.th), self.y + LASER_X * math.sin(self.th)
        steps = np.arange(0.12, RANGE_MAX, self.res / 2)
        px = lx + np.cos(ang + self.th)[:, None] * steps[None, :]
        py = ly + np.sin(ang + self.th)[:, None] * steps[None, :]
        hit = self.solid_at(px, py)
        first = np.where(hit.any(1), hit.argmax(1), -1)
        r = np.where(first >= 0, steps[np.maximum(first, 0)], np.inf) + self.rng.normal(0.0, 0.004, n)
        m = LaserScan()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'laser_link'
        m.angle_min, m.angle_max, m.angle_increment = float(ang[0]), float(ang[-1]), float(ang[1] - ang[0])
        m.range_min, m.range_max, m.scan_time = 0.1, 12.0, 0.1
        m.ranges = [float(v) if np.isfinite(v) else float('inf') for v in r]
        self.scan_pub.publish(m)

    def depth(self):                                                   # 낮은 장애물 없음: 빈 점구름이 '정상 생존 신호'
        h = Header(stamp=self.get_clock().now().to_msg(), frame_id='base_footprint')
        self.depth_pub.publish(point_cloud2.create_cloud_xyz32(h, np.empty((0, 3), np.float32)))


def main():
    rclpy.init()
    node = GridMock(sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5]))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
