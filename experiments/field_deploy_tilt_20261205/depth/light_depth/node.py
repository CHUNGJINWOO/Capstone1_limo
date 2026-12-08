#!/usr/bin/env python3
"""[Claude-05 12-02] 경량 Depth 장애물 노드(초안). depth image만 구독한다(점군 없음).
발행: /depth_obstacles/points(base_footprint, 장애물만; 비어 있어도 발행 = 생존 신호), /depth_obstacles/clearing_points(바닥 끝점),
/auto_mapping/depth_status(JSON state·code). 처리 실패면 장애물 점군을 발행하지 않는다 → 아래 안전 계층이 '끊김'으로 본다.
실행: python3 -m light_depth.node  (PYTHONPATH에 perception 폴더)"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from .core import Projector, Settings, depth_to_metres

DEFAULTS = dict(image_topic='/camera/depth/image_raw', info_topic='/camera/depth/camera_info', base_frame='base_footprint',
                processing_hz=8.0, data_timeout_sec=0.38, min_range=0.20, max_range=2.50, min_height=0.025,
                max_height=0.35, self_radius=0.19, stride=2, voxel=0.03, min_points=3, floor_band=0.025, clear_bins=64,
                clear_range_step=0.0, clear_height_step=0.0)


class LightDepth(Node):
    def __init__(self):
        super().__init__('light_depth_obstacles')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        self.settings = Settings(**{k: p(k) for k in ('min_range', 'max_range', 'min_height', 'max_height', 'self_radius',
                                                       'stride', 'voxel', 'min_points', 'floor_band', 'clear_bins',
                                                       'clear_range_step', 'clear_height_step')})
        hz, self.timeout = float(p('processing_hz')), float(p('data_timeout_sec'))
        if not (math.isfinite(hz) and 0 < hz <= 30 and math.isfinite(self.timeout) and self.timeout > 0):
            raise ValueError('INVALID_DEPTH_SETTINGS')
        self.period, self.base = 1.0 / hz, p('base_frame')
        self.next_due = 0.0
        self.info = self.projector = self.key = None
        self.last_ok = None
        self.last_stamp = None
        self.state = {'state': 'waiting', 'code': 'DEPTH_MISSING'}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        sensor = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.out = self.create_publisher(PointCloud2, '/depth_obstacles/points', reliable)
        self.clear_out = self.create_publisher(PointCloud2, '/depth_obstacles/clearing_points', reliable)
        self.status = self.create_publisher(String, '/auto_mapping/depth_status', 10)
        # 비용지도 전용 기울기 보정 출력(원본 토픽은 그대로). 기울기는 tilt_scan_filter 가 /tilt_up 으로 낸다.
        self.level_out = self.create_publisher(PointCloud2, '/depth_obstacles/points_leveled', reliable)
        self.level_clear_out = self.create_publisher(PointCloud2, '/depth_obstacles/clearing_points_leveled', reliable)
        self.tilt = self.tilt_t = None
        self.create_subscription(Vector3Stamped, '/tilt_up', self.on_tilt, 10)
        self.create_subscription(CameraInfo, p('info_topic'), self.on_info, sensor)
        # raw=True: 처리할 프레임만 역직렬화한다(나머지 프레임의 512 KB 복사·변환을 파이썬에서 하지 않는다).
        self.create_subscription(Image, p('image_topic'), self.on_raw, sensor, raw=True)
        self.create_timer(0.1, self.publish_status)

    def on_tilt(self, message):
        self.tilt, self.tilt_t = (message.vector.x, message.vector.y), time.monotonic()

    def current_tilt(self):
        """2° 미만이거나 0.5 s 넘게 끊기면 None(보정 없음). 15° 를 넘는 값도 믿지 않는다."""
        if self.tilt is None or time.monotonic() - self.tilt_t > 0.5:
            return None
        size = math.hypot(*self.tilt)
        return self.tilt if math.sin(math.radians(2.0)) <= size <= math.sin(math.radians(15.0)) else None

    def on_info(self, message):
        self.info = message

    def on_raw(self, blob):
        now = time.monotonic()
        # 예정 시각 방식: '직전 처리 뒤 최소 간격' 방식은 입력 주기와 겹치면 목표보다 낮아진다(12-01 3.06 Hz 원인).
        if now < self.next_due - 0.005:
            return
        self.next_due = max(self.next_due + self.period, now + self.period * 0.5)
        try:
            self.process_image(deserialize_message(blob, Image))
        except (ValueError, TransformException) as exc:
            self.fail('DEPTH_FILTER_OR_TF_ERROR', str(exc)[:160])

    def process_image(self, m):  # 이름 주의: Node.handle(내부 속성)과 겹치면 안 된다
        if self.info is None:
            raise ValueError('NO_CAMERA_INFO')
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if not m.header.frame_id or not (-0.2 <= age <= self.timeout):
            raise ValueError('STALE_OR_BAD_STAMP age=%.3f' % age)
        if self.last_stamp is not None and stamp <= self.last_stamp:
            raise ValueError('STAMP_NOT_ADVANCING')
        # 카메라 장착은 고정 장치이므로 영상 시각의 TF를 기다리지 않고 최신 값을 쓴다(바퀴 TF 등 움직이는 연결은 경로에 없음).
        tr = self.tf.lookup_transform(self.base, m.header.frame_id, rclpy.time.Time()).transform
        q, t = tr.rotation, tr.translation
        key = (tuple(self.info.k), m.width, m.height, t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        if key != self.key:
            if (self.info.width, self.info.height) != (m.width, m.height):
                raise ValueError('CAMERA_INFO_SIZE_MISMATCH')
            self.projector = Projector(self.info.k, m.width, m.height, tr, self.settings)
            self.key = key
        depth = depth_to_metres(m.data, m.width, m.height, m.step, m.encoding, bool(m.is_bigendian))
        obstacles, clearing, counts = self.projector.process(depth)
        if counts['valid_points'] == 0:
            self.fail('DEPTH_NO_VALID_POINTS')
            return
        header = Header(stamp=m.header.stamp, frame_id=self.base)
        self.out.publish(point_cloud2.create_cloud_xyz32(header, obstacles))
        self.clear_out.publish(point_cloud2.create_cloud_xyz32(header, clearing))
        tilt = self.current_tilt()
        lo, lc = (obstacles, clearing) if tilt is None else self.projector.process(depth, tilt)[:2]
        self.level_out.publish(point_cloud2.create_cloud_xyz32(header, lo))
        self.level_clear_out.publish(point_cloud2.create_cloud_xyz32(header, lc))
        self.last_ok, self.last_stamp = time.monotonic(), stamp
        self.state = {'state': 'ready', 'code': 'DEPTH_READY', 'source_stamp_sec': stamp, **counts}

    def fail(self, code, message=''):
        # 첫 유효 출력 전의 실패(영상·camera_info·TF가 아직 없음 등)는 'waiting': 아래 안전 계층은 'error'를 즉시 래치하므로
        # 기동 순서만으로 래치되지 않게 한다. 장애물 점군을 내지 않으므로 안전 계층은 계속 '입력 없음'(출력 0)이다.
        # 한 번이라도 정상 출력한 뒤의 실패는 지금처럼 'error'.
        self.state = {'state': 'waiting' if self.last_ok is None else 'error', 'code': code, 'message': message}

    def publish_status(self):
        payload = dict(self.state)
        if payload['state'] == 'ready':
            age = self.get_clock().now().nanoseconds * 1e-9 - self.last_stamp
            if not (-0.2 <= age <= self.timeout):
                payload = {'state': 'error', 'code': 'DEPTH_STALE', 'age_sec': round(age, 3)}
        self.status.publish(String(data=json.dumps(payload)))


def main():
    rclpy.init()
    node = LightDepth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
