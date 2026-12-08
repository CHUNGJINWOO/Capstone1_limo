#!/usr/bin/env python3
"""계단·추락 위험 관측 노드(후보). 깊이 영상 + 카메라 TF → cliff_profile 판정 → 관측 JSON·위험 지점 점군. 속도를 만들거나 멈추지 않는다.

데이터 흐름
  /camera/depth_image(32FC1 m 또는 16UC1 mm) + CameraInfo + TF(base_frame ← 영상 frame, 영상 시각)
    → ~observation (cliff-observation/1-candidate JSON, 매 영상 + 입력이 끊기면 UNKNOWN 반복)
    → ~hazard_points (PointCloud2, base_frame): Nav2 costmap의 **표시 전용** 층에 넣는 위험 지점
    → (선택, 시뮬 전용) /cliff_detection/sim_observation: 기존 Safety Gate의 cliff-observation/0-sim 입력. 정지는 Gate가 한다.

안전 계약
  - 입력 누락·오래됨·TF 없음·보정 누락·시각 역행은 모두 UNKNOWN이다. UNKNOWN은 안전이 아니다(Gate 계약에서 전진 veto).
  - GROUND_OBSERVED는 주행 허가가 아니다. 사각지대(카메라 바로 앞)는 판정 범위 밖이다.
  - Gate 계약 발행은 use_sim_time=true이고 노드 이름이 cliff_observer_sim_only일 때만 허용한다(실차 사용 금지).
  - 실차는 깊이가 있는 Edge에서 실행해야 하며, 카메라 외부 보정·CameraInfo·제동거리 확인 전에는 연결하지 않는다.

좌표: base_frame(x 앞, y 왼쪽, z 위). frame_convention 'body'는 영상 frame의 TF가 x 앞/z 위인 시뮬(depth_camera_link)용,
'optical'은 z 앞인 실제 optical frame용.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cliff_profile as cp                                           # noqa: E402

import rclpy                                                          # noqa: E402
from rclpy.clock import Clock, ClockType                              # noqa: E402
from rclpy.executors import ExternalShutdownException                 # noqa: E402
from rclpy.node import Node                                           # noqa: E402
from rclpy.qos import qos_profile_sensor_data                         # noqa: E402
from rclpy.time import Time                                           # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField  # noqa: E402
from std_msgs.msg import String                                       # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener    # noqa: E402

# body 규약(x 앞, y 왼쪽, z 위)의 frame → optical(x 오른쪽, y 아래, z 앞) 회전
BODY_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
SIM_GATE_TOPIC = '/cliff_detection/sim_observation'
SIM_NODE_NAME = 'cliff_observer_sim_only'


def quat_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if not n > 1e-6:
        raise ValueError('invalid quaternion')
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def depth_array(msg) -> np.ndarray:
    """영상 메시지 → 깊이 [m]. 16UC1의 0은 '측정 없음'. 크기·step이 맞지 않으면 ValueError."""
    kinds = {'32FC1': ('f4', 4, 1.0), '16UC1': ('u2', 2, 0.001)}
    if msg.encoding not in kinds:
        raise ValueError('unsupported encoding %s' % msg.encoding)
    code, size, scale = kinds[msg.encoding]
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * size or len(msg.data) < msg.step * msg.height:
        raise ValueError('truncated depth image')
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + code)
    raw = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data), strides=(msg.step, size))
    depth = raw.astype(np.float64) * scale
    depth[depth <= 0] = np.nan
    return depth


class CliffProfileNode(Node):
    def __init__(self):
        super().__init__(SIM_NODE_NAME)
        defaults = {'depth_topic': '/camera/depth_image', 'camera_info_topic': '/camera/camera_info', 'base_frame': 'base_footprint',
                    'camera_frame': '', 'frame_convention': 'optical', 'floor_z': 0.0, 'required_m': 0.8, 'half_width': 0.19,
                    'assumed_hfov_rad': 0.0, 'stale_after_sec': 0.3, 'tf_timeout_sec': 0.05, 'publish_sim_gate_contract': False}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value
        self.base_frame, self.camera_frame = g('base_frame'), g('camera_frame')
        if g('frame_convention') not in ('body', 'optical'):
            raise ValueError("frame_convention must be 'body' or 'optical'")
        self.body = g('frame_convention') == 'body'
        self.params = cp.Params(floor_z=float(g('floor_z')), required_m=float(g('required_m')), half_width=float(g('half_width')))
        self.hfov = float(g('assumed_hfov_rad'))
        sim = bool(self.get_parameter('use_sim_time').value) if self.has_parameter('use_sim_time') else False
        if self.hfov and not sim:
            raise ValueError('assumed_hfov_rad(보정 대신 가정값)는 시뮬에서만 허용')
        self.gate_pub = None
        if bool(g('publish_sim_gate_contract')):
            if not sim or self.get_name() != SIM_NODE_NAME:
                raise ValueError('Gate 계약 발행은 use_sim_time=true인 %s에서만(실차 사용 금지)' % SIM_NODE_NAME)
            self.gate_pub = self.create_publisher(String, SIM_GATE_TOPIC, 10)
        self.stale_after = float(g('stale_after_sec'))
        self.tf_timeout = float(g('tf_timeout_sec'))
        self.intrinsics = None
        self.last_stamp = None
        self.last_good_mono = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.obs_pub = self.create_publisher(String, '~/observation', 10)
        self.points_pub = self.create_publisher(PointCloud2, '~/hazard_points', 10)
        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        # 단조 시계: 시뮬 시계가 멈춰도 UNKNOWN 알림이 계속 나가게 한다.
        self.create_timer(0.1, self.heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_info(self, msg):
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx > 0 and fy > 0 and all(math.isfinite(v) for v in (fx, fy, cx, cy)):
            self.intrinsics = (fx, fy, cx, cy, msg.width, msg.height)

    def camera(self, msg):
        if self.intrinsics and (self.intrinsics[4], self.intrinsics[5]) == (msg.width, msg.height):
            fx, fy, cx, cy = self.intrinsics[:4]
        elif self.hfov:                                              # 시뮬 전용 가정값(CameraInfo가 없는 sim 대비)
            fx = fy = (msg.width / 2) / math.tan(self.hfov / 2)
            cx, cy = msg.width / 2, msg.height / 2
        else:
            raise LookupError('NO_CALIBRATION')
        frame = self.camera_frame or msg.header.frame_id
        tf = self.buffer.lookup_transform(self.base_frame, frame, Time.from_msg(msg.header.stamp),
                                          timeout=rclpy.duration.Duration(seconds=self.tf_timeout))
        q, t = tf.transform.rotation, tf.transform.translation
        rotation = quat_matrix(q.x, q.y, q.z, q.w)
        if self.body:
            rotation = rotation @ BODY_FROM_OPTICAL
        return cp.Camera(fx, fy, cx, cy, rotation, np.array([t.x, t.y, t.z]))

    def unknown(self, reason):
        return {'contract': cp.CONTRACT, 'state': 'UNKNOWN', 'classification': reason, 'hazard_x_m': None, 'lanes': []}

    def on_depth(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0 or (self.last_stamp is not None and stamp <= self.last_stamp):
            self.publish(self.unknown('STAMP_NOT_ADVANCING'), None, msg.header)
            return
        self.last_stamp = stamp
        try:
            result = cp.observe(depth_array(msg), self.camera(msg), self.params)
        except LookupError as exc:                                    # tf2 예외도 LookupError 계열이 아니므로 아래에서 따로 처리
            self.publish(self.unknown(str(exc) or 'NO_CALIBRATION'), None, msg.header)
            return
        except TransformException:
            self.publish(self.unknown('TF_UNAVAILABLE'), None, msg.header)
            return
        except ValueError as exc:
            self.publish(self.unknown('INVALID_INPUT:%s' % str(exc)[:60]), None, msg.header)
            return
        self.last_good_mono = time.monotonic()
        self.publish(result, stamp, msg.header)

    def heartbeat(self):
        if self.last_good_mono is None or time.monotonic() - self.last_good_mono > self.stale_after:
            self.publish(self.unknown('NO_FRESH_DEPTH'), None, None)

    def publish(self, result, source_stamp, header):
        # source_stamp: 판정에 쓴 영상 시각(Gate 계약). image_stamp: 이 관측을 일으킨 영상 시각(실패 포함, 분석·진단용).
        image_stamp = None if header is None else header.stamp.sec + header.stamp.nanosec * 1e-9
        out = dict(result, source_stamp=source_stamp, image_stamp=image_stamp)
        self.obs_pub.publish(String(data=json.dumps(out)))
        if self.gate_pub is not None:
            self.gate_pub.publish(String(data=json.dumps(cp.to_sim_contract(result, source_stamp or 0.0))))
        if header is None:
            return
        points = cp.hazard_points(result, self.params)
        if len(points):
            cloud = PointCloud2()
            cloud.header.stamp, cloud.header.frame_id = header.stamp, self.base_frame
            cloud.height, cloud.width = 1, len(points)
            cloud.point_step, cloud.row_step = 12, 12 * len(points)
            cloud.is_dense, cloud.is_bigendian = True, False
            cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
            cloud.data = points.astype('<f4').tobytes()
            self.points_pub.publish(cloud)


def main():
    rclpy.init()
    node = CliffProfileNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
