#!/usr/bin/env python3
"""SIMULATION 전용(Claude-05, 2026-11-30): Gazebo 깊이 영상 → 실차 Astra 드라이버와 같은 모양의 토픽.

왜 필요한가
  Gazebo depth_camera는 32FC1(미터, 평면 깊이)을 내고 CameraInfo 이름·프레임이 실차와 다르다. 실차의 Edge → Central
  경로(depth_codec 압축 → central_net → Central 복원 → central_ingress 점군)를 그대로 시험하려면 같은 형식이 필요하다.
출력
  /camera/depth/image_raw    16UC1(mm), 값이 없으면 0. QoS Reliable.
  /camera/depth/camera_info  같은 stamp·frame. QoS BestEffort(실차 드라이버와 같게 해 구독 QoS 문제를 재현할 수 있게).
  frame_id = camera_depth_optical_frame(x 오른쪽, y 아래, z 전방). TF는 Edge launch의 static_transform_publisher가 낸다.
내부 파라미터는 모델의 horizontal_fov와 영상 크기에서 계산한 이상적인 핀홀 값이다(왜곡 없음). 실차의 보정값·잡음·
반사 표면의 빈 화소는 흉내 내지 않는다.
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

WIDTH, HEIGHT, HFOV = 640, 400, 1.15                   # models/limo_eval_diff_depth/model.sdf와 같아야 한다
FRAME = 'camera_depth_optical_frame'


class Adapter(Node):
    def __init__(self):
        super().__init__('sim_depth_adapter')
        q = lambda rel: QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2, reliability=rel)
        self.img = self.create_publisher(Image, '/camera/depth/image_raw', q(ReliabilityPolicy.RELIABLE))
        self.info = self.create_publisher(CameraInfo, '/camera/depth/camera_info', q(ReliabilityPolicy.BEST_EFFORT))
        # 1 MB 영상은 UDP loopback에서 BestEffort로 받으면 조각이 빠져 프레임이 사라진다(dp1에서 6 Hz 중 약 3.4 Hz). 브리지는 Reliable.
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, q(ReliabilityPolicy.RELIABLE))
        fx = (WIDTH / 2) / math.tan(HFOV / 2)
        cx, cy = (WIDTH - 1) / 2, (HEIGHT - 1) / 2
        self.cal = CameraInfo(width=WIDTH, height=HEIGHT, distortion_model='plumb_bob', d=[0.0] * 5,
                              k=[fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0],
                              r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                              p=[fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
        self.count, self.bad, self.t0, self.first_stamp, self.last_stamp = 0, 0, None, None, None
        self.create_timer(5.0, self.report)

    def on_depth(self, m):
        if (m.width, m.height, m.encoding) != (WIDTH, HEIGHT, '32FC1') or m.step != WIDTH * 4:
            self.bad += 1
            if self.bad == 1:
                self.get_logger().error('예상과 다른 깊이 영상: %dx%d %s step=%d' % (m.width, m.height, m.encoding, m.step))
            return
        d = np.frombuffer(bytes(m.data), dtype='>f4' if m.is_bigendian else '<f4')
        valid = np.isfinite(d) & (d > 0) & (d < 65.0)          # 범위 밖(±inf)은 '값 없음' 0
        mm = np.zeros(d.shape, dtype='<u2')
        mm[valid] = np.rint(d[valid] * 1000.0).astype('<u2')
        out = Image(width=WIDTH, height=HEIGHT, encoding='16UC1', is_bigendian=0, step=WIDTH * 2)
        out.header.stamp, out.header.frame_id = m.header.stamp, FRAME
        out.data = mm.tobytes()
        self.cal.header = out.header
        self.info.publish(self.cal)
        self.img.publish(out)
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.first_stamp is None:
            self.first_stamp, self.t0 = stamp, time.monotonic()
        self.count, self.last_stamp = self.count + 1, stamp

    def report(self):
        if self.count > 1:
            sim, wall = self.last_stamp - self.first_stamp, time.monotonic() - self.t0
            self.get_logger().info('SIM_DEPTH ' + json.dumps({
                'frames': self.count, 'bad': self.bad, 'sim_hz': round((self.count - 1) / max(sim, 1e-6), 2),
                'rtf_since_first': round(sim / max(wall, 1e-6), 3)}))


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
