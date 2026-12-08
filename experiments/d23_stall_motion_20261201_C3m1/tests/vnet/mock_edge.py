"""D5 가상망 시험의 Mock Edge — 실제 LIMO가 아니다. 2D 방 안의 차동 구동 로봇 모형.

무엇: 바퀴 입력은 **오직 실제 C++ Edge Command Gate의 출력 /fleet/nav_cmd_vel**이다(마지막 입력 0.3 s 뒤 0). 이 입력으로 자세를 적분해
      /odom_nav2·/odom·TF(odom→base_footprint)·/tf_static·/scan(레이캐스트, frame laser_link, ±110°)을 낸다.
      Depth는 H107 실측 bag의 원본 프레임을 현재 stamp로 반복 재생하며, 압축은 별도의 실제 C++ depth_codec이 한다.
      원시 PointCloud(/camera/depth/points)도 일부러 낸다: 원격 구독자가 없어 링크를 넘지 않는지 시험하기 위해서다.
안전: 모터·시리얼 장치·실제 /cmd_vel이 없다. 로그(edge_out.csv)는 '바퀴 모형에 실제로 들어간 명령'의 증거다.
제어 파일: $D5_OUT/sensor_off가 있으면 scan·odom 발행을 멈춘다(센서 중단 주입).
단위: m, rad, m/s, rad/s, 시각은 벽시각 초.
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, CameraInfo, Image, LaserScan, PointCloud2
from std_msgs.msg import Float32MultiArray
from tf2_msgs.msg import TFMessage

OUT = os.environ['D5_OUT']
# 방(6 × 5 m)과 장애물: 선분 목록 ((x1,y1),(x2,y2))
def box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


SEGMENTS = box(0.0, 0.0, 6.0, 5.0) + box(2.6, 2.2, 3.2, 2.8) + box(4.6, 0.8, 5.0, 1.6) + [((3.8, 5.0), (3.8, 3.6))]
RADIUS = 0.16


def raycast(x, y, angles):
    segs = np.array(SEGMENTS, dtype=float)                      # (N,2,2)
    p, r = segs[:, 0], segs[:, 1] - segs[:, 0]
    d = np.stack([np.cos(angles), np.sin(angles)], axis=1)      # (M,2)
    denom = d[:, None, 0] * r[None, :, 1] - d[:, None, 1] * r[None, :, 0]
    qp = p[None, :, :] - np.array([x, y])
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (qp[..., 0] * r[None, :, 1] - qp[..., 1] * r[None, :, 0]) / denom
        u = (qp[..., 0] * d[:, None, 1] - qp[..., 1] * d[:, None, 0]) / denom
    t = np.where((np.abs(denom) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    return t.min(axis=1)


def clearance(x, y):
    best = 1e9
    for (ax, ay), (bx, by) in SEGMENTS:
        vx, vy = bx - ax, by - ay
        k = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / (vx * vx + vy * vy)))
        best = min(best, math.hypot(x - ax - k * vx, y - ay - k * vy))
    return best


def static_tf(parent, child, x=0.0, y=0.0, z=0.0, q=(0.0, 0.0, 0.0, 1.0)):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    return t


def load_depth(bag, limit=30):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/camera/depth/image_raw', '/camera/depth/camera_info']))
    images, info = [], None
    while reader.has_next() and (len(images) < limit or info is None):
        topic, data, _ = reader.read_next()
        if topic.endswith('image_raw') and len(images) < limit:
            images.append(deserialize_message(data, Image))
        elif topic.endswith('camera_info') and info is None:
            info = deserialize_message(data, CameraInfo)
    return images, info


# [Depth] D5_REAL_CAMERA=1: 11-30 실차 카메라 드라이버와 같은 발행 방식을 흉내 낸다.
#   CameraInfo는 /camera/depth/camera_info에 BestEffort로, 카메라 내부 변환은 /tf_static이 아니라 **동적 /tf**로 낸다
#   (값은 실차 bag 20261130_field_192001/181450_f5depth에서 읽은 것. camera_color_frame은 실차처럼 부모가 둘).
REAL_CAMERA = os.environ.get('D5_REAL_CAMERA') == '1'
_CM = ((-0.00062, 0.02993, 0.00026), (-0.00422, -0.00618, -0.00195, 0.99997))
_OPT = (-0.5, 0.5, -0.5, 0.5)
REAL_CAMERA_TF = (('camera_link', 'camera_depth_frame', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
                  ('camera_link', 'camera_color_frame', _CM[0], _CM[1]),
                  ('camera_depth_frame', 'camera_color_frame', _CM[0], _CM[1]),
                  ('camera_depth_frame', 'camera_depth_optical_frame', (0.0, 0.0, 0.0), _OPT),
                  ('camera_color_frame', 'camera_color_optical_frame', (0.0, 0.0, 0.0), _OPT))


# 시험용 Edge 시계 오차[ms]: +면 Edge(LIMO)의 header.stamp가 Central 시계보다 앞선다. 0이면 원래 동작.
STAMP_OFFSET_NS = int(float(os.environ.get('D5_MOCK_STAMP_OFFSET_MS', '0')) * 1e6)


class MockEdge(Node):
    def stamp(self):
        return (self.get_clock().now() + Duration(nanoseconds=STAMP_OFFSET_NS)).to_msg()

    def __init__(self, bag):
        super().__init__('d5_mock_edge')
        self.x, self.y, self.th = 1.0, 1.0, 0.0
        self.ox = self.oy = self.oth = 0.0                      # odom 좌표계(시작 자세 = 0)
        self.v = self.w = 0.0
        self.cmd_t = 0.0
        self.last = time.monotonic()
        self.rng = np.random.default_rng(5)
        self.images, self.info = load_depth(bag) if bag else ([], None)
        self.k = 0
        self.log = open(os.path.join(OUT, 'edge_out.csv'), 'a', buffering=1)
        self.pose_log = open(os.path.join(OUT, 'edge_pose.csv'), 'a', buffering=1)
        # 바퀴 입력 토픽: 기본은 Edge Gate 출력. Watchdog·Safety Gate를 포함한 구성에서는 최종 writer(Safety Gate) 출력.
        self.create_subscription(Twist, os.environ.get('D5_MOCK_WHEEL', '/fleet/nav_cmd_vel'), self.on_cmd, 50)
        # 실제 Safety Gate가 요구하는 입력(선택). 값은 Mock 운동에서 계산한 것이며 실제 ICP 품질이 아니다.
        self.safety_inputs = os.environ.get('D5_MOCK_SAFETY') == '1'
        self.frozen = None                             # I-1 주입: 멈춘 LiDAR odom 위치
        # [후보 12-01] D5_MOCK_LIDAR_NOISE=<csv: dx,dy[m] 10 Hz>: 실차 정지 기록의 위치 잡음을 Mock LiDAR odom에 더하고 10 Hz로 낸다.
        # 잡음이 없으면 '멈춘 위치'가 정확히 0이라 실제 LiDAR에서의 미감지를 재현할 수 없다. 미지정 = 이전과 같다(50 Hz, 잡음 0).
        path = os.environ.get('D5_MOCK_LIDAR_NOISE')
        self.noise = np.loadtxt(path, delimiter=',') if path else None
        self.noise_i, self.noise_t = int(os.environ.get('D5_MOCK_NOISE_START', '0')), 0.0   # 반복 시험마다 다른 잡음 구간
        if self.safety_inputs:
            self.lidar_odom_pub = self.create_publisher(Odometry, '/odometry/lidar_odom', 20)
            self.diag_pub = self.create_publisher(Float32MultiArray, '/diagnostics/f4_latency', 10)
        # [후보 v6s2] D5_MOCK_IMU=1: 모의 자이로 z(= 차체가 실제로 도는 속도)를 낸다. 'inject_rot_stall'이면 바퀴 odom은 명령대로인데 차체는 돌지 않는다.
        self.imu_pub = self.create_publisher(Imu, '/imu', qos_profile_sensor_data) if os.environ.get('D5_MOCK_IMU') == '1' else None
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, '/odom_nav2', 20)
        # 실제 Safety Gate는 /odom을 Reliable로 구독한다(w01: BestEffort면 'wheel_odom 미준비'). 그 구성에서만 Reliable로 낸다.
        self.odom2_pub = self.create_publisher(Odometry, '/odom', 20 if os.environ.get('D5_MOCK_SAFETY') == '1' else qos_profile_sensor_data)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        static = self.create_publisher(TFMessage, '/tf_static', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        half = (-0.5, 0.5, -0.5, 0.5)                           # camera_link → 광학 좌표(X 오른쪽·Y 아래·Z 전방)
        frame = self.info.header.frame_id if self.info else 'camera_depth_optical_frame'
        # [12-01] 장착 높이는 환경변수로 바꿀 수 있다(기본값은 이전 시험과 같다). 현장 TF를 흉내 낼 때: LASER_Z=-0.034, CAMERA_Z=0.04, BASE_Z=0.15(보정) 또는 0(보정 전).
        mh = lambda k, v: float(os.environ.get(k, v))
        fixed = [static_tf('base_footprint', 'base_link', z=mh('D5_MOCK_BASE_Z', 0.15)),
                 static_tf('base_link', 'laser_link', z=mh('D5_MOCK_LASER_Z', 0.03)),
                 static_tf('base_link', 'camera_link', x=0.08, z=mh('D5_MOCK_CAMERA_Z', 0.05))]
        if not REAL_CAMERA:
            fixed.append(static_tf('camera_link', frame, q=half))
        static.publish(TFMessage(transforms=fixed))
        if REAL_CAMERA:
            self.create_timer(0.1, self.camera_tf)
        if self.images:
            self.img_pub = self.create_publisher(Image, '/mock_cam/depth/image_raw', qos_profile_sensor_data)
            self.info_pub = self.create_publisher(CameraInfo, '/mock_cam/depth/camera_info', qos_profile_sensor_data)
            # 실차: 드라이버가 링크가 읽는 이름으로 직접, BestEffort로 낸다(코덱의 CameraInfo는 다른 이름).
            self.real_info_pub = self.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data) if REAL_CAMERA else None
            self.cloud_pub = self.create_publisher(PointCloud2, '/camera/depth/points', qos_profile_sensor_data)
            self.create_timer(1.0 / 15.0, self.depth)
            self.create_timer(0.2, self.cloud)
        self.create_timer(0.02, self.step)
        self.create_timer(0.1, self.scan)

    def on_cmd(self, m):
        self.v, self.w, self.cmd_t = m.linear.x, m.angular.z, time.monotonic()
        self.log.write(f'{time.time():.4f},{m.linear.x:.4f},{m.angular.z:.4f}\n')

    def off(self):
        return os.path.exists(os.path.join(OUT, 'sensor_off'))

    def injected(self, name):
        """I-1 시험 주입 표시($OUT/<name> 내용이 '1'). 센서 **모형 입력**만 바꾼다. 파일이 없으면 주입 없음."""
        try:
            with open(os.path.join(OUT, name)) as f:
                return f.read().strip() == '1'
        except OSError:
            return False

    def step(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        v, w = (self.v, self.w) if now - self.cmd_t < 0.3 else (0.0, 0.0)
        nx = self.x + v * math.cos(self.th) * dt
        ny = self.y + v * math.sin(self.th) * dt
        if v and clearance(nx, ny) < RADIUS:
            self.pose_log.write(f'{time.time():.4f},COLLISION,{nx:.3f},{ny:.3f}\n')
            v, nx, ny = 0.0, self.x, self.y
        self.x, self.y = nx, ny
        body_w = 0.0 if self.injected('inject_rot_stall') else w
        self.th += body_w * dt
        self.ox += v * math.cos(self.oth) * dt
        self.oy += v * math.sin(self.oth) * dt
        self.oth += body_w * dt
        if self.off():
            return
        stamp = self.stamp()
        if self.imu_pub is not None:
            imu = Imu()
            imu.header.stamp, imu.header.frame_id = stamp, 'imu_link'
            imu.angular_velocity.z = body_w
            self.imu_pub.publish(imu)
        q = (math.sin(self.oth / 2), math.cos(self.oth / 2))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom_pub.publish(o)
        self.odom2_pub.publish(o)
        if self.safety_inputs:
            lidar = o
            if self.injected('inject_lidar_freeze'):       # 바퀴는 도는데 LiDAR odom 위치가 멈춤 = Gate의 정체 판정 입력
                if self.frozen is None:
                    self.frozen = (self.ox, self.oy)
                lidar = Odometry()
                lidar.header, lidar.child_frame_id = o.header, o.child_frame_id
                lidar.pose.pose.position.x, lidar.pose.pose.position.y = self.frozen
                lidar.pose.pose.orientation = o.pose.pose.orientation
            else:
                self.frozen = None
            if self.noise is None:
                self.lidar_odom_pub.publish(lidar)
            elif now - self.noise_t >= 0.095:
                self.noise_t = now
                dx, dy = self.noise[self.noise_i % len(self.noise)]
                self.noise_i += 1
                noisy = Odometry()
                noisy.header, noisy.child_frame_id = o.header, o.child_frame_id
                noisy.pose.pose.position.x = lidar.pose.pose.position.x + float(dx)
                noisy.pose.pose.position.y = lidar.pose.pose.position.y + float(dy)
                noisy.pose.pose.orientation = lidar.pose.pose.orientation
                self.lidar_odom_pub.publish(noisy)
            # 계약 v2(11개): [3]=inlier, [6]=valid, [7]=ratio, [8]=err[m], [9]=residual p90[m]
            inliers = 10.0 if self.injected('inject_icp_low') else 220.0      # 하한(100) 미만 = ICP 품질 저하
            self.diag_pub.publish(Float32MultiArray(data=[0.0, 0.0, 0.0, inliers, 0.0, 0.0, 240.0, 0.92, 0.01, 0.02, 0.0]))
        t = static_tf('odom', 'base_footprint', x=self.ox, y=self.oy, q=(0.0, 0.0, q[0], q[1]))
        t.header.stamp = stamp
        self.tf_pub.publish(TFMessage(transforms=[t]))
        self.pose_log.write(f'{time.time():.4f},POSE,{self.x:.4f},{self.y:.4f},{self.th:.4f}\n') if int(now * 50) % 5 == 0 else None

    def scan(self):
        if self.off():
            return
        n = 248
        amin, amax = -1.9198621771937625, 1.9198621771937625
        inc = (amax - amin) / (n - 1)
        angles = amin + inc * np.arange(n)
        ranges = raycast(self.x, self.y, angles + self.th) + self.rng.normal(0.0, 0.004, n)
        m = LaserScan()
        m.header.stamp, m.header.frame_id = self.stamp(), 'laser_link'
        m.angle_min, m.angle_max, m.angle_increment = amin, amax, inc
        m.range_min, m.range_max, m.scan_time = 0.1, 10.0, 0.1
        m.ranges = [float(r) if r < 10.0 else float('inf') for r in ranges]
        self.scan_pub.publish(m)

    def depth(self):
        stamp = self.stamp()
        img = self.images[self.k % len(self.images)]
        self.k += 1
        img.header.stamp = stamp
        self.info.header.stamp = stamp
        if REAL_CAMERA:
            img.header.frame_id = 'camera_color_optical_frame'       # 실차 Depth는 color 광학 좌표에 정렬돼 있다
        self.info.header.frame_id = img.header.frame_id
        if self.real_info_pub is not None:
            self.real_info_pub.publish(self.info)
        self.info_pub.publish(self.info)
        self.img_pub.publish(img)

    def camera_tf(self):
        if self.off():
            return
        stamp, out = self.stamp(), []
        for parent, child, p, q in REAL_CAMERA_TF:
            t = static_tf(parent, child, x=p[0], y=p[1], z=p[2], q=q)
            t.header.stamp = stamp
            out.append(t)
        self.tf_pub.publish(TFMessage(transforms=out))

    def cloud(self):
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = self.stamp(), 'camera_depth_optical_frame'
        m.width, m.height, m.point_step, m.row_step = 640, 100, 16, 10240
        m.data = bytes(1024000)
        self.cloud_pub.publish(m)



def _shutdown_race(exc):
    """[V3 2026-11-29] 종료 신호가 컨텍스트를 먼저 닫은 뒤 spin·타이머가 내는 RCLError(대기 집합·publish)만 정상 종료로 본다.
    컨텍스트가 아직 살아 있을 때의 오류는 진짜 결함이므로 그대로 올린다."""
    return isinstance(exc, RCLError) and not rclpy.ok()

def main():
    rclpy.init()
    node = MockEdge(sys.argv[1] if len(sys.argv) > 1 else '')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError as exc:
        if not _shutdown_race(exc):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
