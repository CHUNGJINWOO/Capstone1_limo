#!/usr/bin/env python3
"""RGB-D 를 가볍게 기록하기 위한 압축 중계와, 오프라인에서 되돌리는 복원.

사용
  record_relay.py record  [--hz 5] [--jpeg 90] [--crop-top]   # 카메라 원본 → /rec/rgb/compressed, /rec/depth/compressed, /rec/camera_info
  record_relay.py restore                                      # 위 세 토픽 → 원래 이름의 원본 영상(재생 때)

학습 메모
  * 원본 RGB 640x480 + 깊이를 30 fps 로 bag 에 넣으면 분당 수 GB 다. RTAB-Map 은 보통 1 Hz 로 처리하므로 5 Hz 쌍이면 넉넉하다.
  * 깊이는 16UC1(mm)을 PNG 로 **무손실** 압축한다. 컬러는 JPEG.
  * 쌍: 헤더 시각 차이가 20 ms 이하인 컬러·깊이만 함께 보낸다. 원래 시각을 그대로 둔다(복원 뒤 TF 와 맞아야 한다).
  * 크기가 다르면(컬러 640x480, 정렬 깊이 640x400) 기록하지 않고 센다. --crop-top 은 컬러 아래쪽을 잘라 깊이에 맞춘다.
    카메라 설정의 color_roi(y=0, 높이 400) 가정이며 **장치에서 확인되지 않았다**. 잘랐다는 사실은 status 에 남는다.
  * 빈 기록을 성공으로 보지 않는다: 5 s 마다 보낸 쌍·버린 이유를 /rec/status 에 낸다.
"""
import argparse
import json

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

RGB, DEPTH, INFO = '/camera/color/image_raw', '/camera/depth/image_raw', '/camera/color/camera_info'
REC_RGB, REC_DEPTH, REC_INFO = '/rec/rgb/compressed', '/rec/depth/compressed', '/rec/camera_info'
SLOP = 0.02


def sec(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def to_bgr(m):
    channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(m.encoding)
    if channels is None:
        raise ValueError('컬러 형식 ' + m.encoding)
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * channels].reshape(m.height, m.width, channels)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a


def to_depth(m):
    if m.encoding not in ('16UC1', 'mono16') or m.is_bigendian:
        raise ValueError('깊이 형식 ' + m.encoding)
    return np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.step // 2)[:, :m.width]


class Record(Node):
    def __init__(self, hz, jpeg, crop):
        super().__init__('rtab_record_relay')
        self.period, self.jpeg, self.crop = 1.0 / hz, jpeg, crop
        self.rgb, self.info, self.last = [], None, -1e18
        self.count = {'pairs': 0, 'rgb_in': 0, 'depth_in': 0, 'no_pair': 0, 'size_mismatch': 0, 'no_info': 0, 'bad_format': 0, 'cropped': 0}
        out = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.prgb = self.create_publisher(CompressedImage, REC_RGB, out)
        self.pdepth = self.create_publisher(CompressedImage, REC_DEPTH, out)
        self.pinfo = self.create_publisher(CameraInfo, REC_INFO, out)
        self.status = self.create_publisher(String, '/rec/status', 10)
        self.depths, self.qos_used = [], {}
        self.waiting = {RGB: self.on_rgb, DEPTH: self.on_depth}
        self.finder = self.create_timer(0.5, self.subscribe_images)
        self.create_subscription(CameraInfo, INFO, lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_timer(5.0, self.report)

    def subscribe_images(self):
        # 큰 영상은 best-effort 로 받으면 조각 하나만 잃어도 장면이 통째로 사라진다. 발행자가 모두 reliable 이면 reliable 로 받는다
        # (best-effort 발행자에 reliable 로 구독하면 아무것도 안 오므로 발행자를 확인한 뒤 정한다).
        for topic, cb in list(self.waiting.items()):
            pubs = self.get_publishers_info_by_topic(topic)
            if not pubs:
                continue
            reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pubs)
            policy = ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT
            self.create_subscription(Image, topic, cb, QoSProfile(depth=5, reliability=policy))
            self.qos_used[topic.split('/')[2]] = 'reliable' if reliable else 'best_effort'
            del self.waiting[topic]
        if not self.waiting:
            self.finder.cancel()

    def on_rgb(self, m):
        self.count['rgb_in'] += 1
        self.rgb = (self.rgb + [m])[-15:]
        self.pair()

    def on_depth(self, m):
        self.count['depth_in'] += 1
        self.depths.append(m)
        if len(self.depths) > 15:                       # 짝이 끝내 오지 않은 가장 오래된 깊이
            self.depths.pop(0)
            self.count['no_pair'] += 1
        self.pair()

    def pair(self):
        # 컬러가 깊이보다 늦게 도착할 수 있다. 짝이 올 가능성이 남아 있으면 기다리고, 더 새 컬러가 지나갔으면 버린다.
        while self.depths:
            m = self.depths[0]
            t = sec(m.header)
            if t - self.last < self.period - 0.01:
                self.depths.pop(0)
                continue
            near = min(self.rgb, key=lambda r: abs(sec(r.header) - t), default=None)
            if near is not None and abs(sec(near.header) - t) <= SLOP:
                self.depths.pop(0)
                self.emit(m, t, near)
            elif self.rgb and sec(self.rgb[-1].header) > t + SLOP:
                self.depths.pop(0)
                self.count['no_pair'] += 1
            else:
                return

    def emit(self, m, t, near):
        if self.info is None:
            self.count['no_info'] += 1
            return
        try:
            color, depth = to_bgr(near), to_depth(m)
        except ValueError:
            self.count['bad_format'] += 1
            return
        info = self.info
        if color.shape[:2] != depth.shape:
            if not (self.crop and color.shape[1] == depth.shape[1] and color.shape[0] > depth.shape[0] and info.height == color.shape[0]):
                self.count['size_mismatch'] += 1
                self.sizes = [list(color.shape[:2]), list(depth.shape), int(info.height)]
                return
            color = color[:depth.shape[0]]
            info = CameraInfo(header=info.header, height=depth.shape[0], width=info.width, distortion_model=info.distortion_model,
                              d=info.d, k=info.k, r=info.r, p=info.p)       # 아래를 자르므로 주점·초점거리는 그대로
            self.count['cropped'] += 1
        ok1, jpg = cv2.imencode('.jpg', color, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg])
        ok2, png = cv2.imencode('.png', depth, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not (ok1 and ok2):
            self.count['bad_format'] += 1
            return
        self.last = t
        self.prgb.publish(CompressedImage(header=near.header, format='jpeg', data=jpg.tobytes()))
        self.pdepth.publish(CompressedImage(header=m.header, format='16UC1; png', data=png.tobytes()))
        # 시각은 컬러 영상에 맞춘다(RTAB-Map 은 rgb 와 camera_info 시각이 같아야 한다)
        self.pinfo.publish(CameraInfo(header=near.header, height=info.height, width=info.width, distortion_model=info.distortion_model,
                                      d=info.d, k=info.k, r=info.r, p=info.p))
        self.count['pairs'] += 1

    def report(self):
        d = dict(self.count, qos=self.qos_used, crop_top=self.crop, sizes=getattr(self, 'sizes', None))
        self.status.publish(String(data=json.dumps(d)))
        (self.get_logger().info if self.count['pairs'] else self.get_logger().warning)('record ' + json.dumps(d))


class Restore(Node):
    def __init__(self, drop_odom_tf=False):
        super().__init__('rtab_restore_relay')
        self.drop_odom_tf = drop_odom_tf                # RGB-D odom 후보: 새 odom TF 발행자가 따로 있으므로 기록의 것을 뺀다
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.prgb, self.pdepth = self.create_publisher(Image, RGB, rel), self.create_publisher(Image, DEPTH, rel)
        self.pinfo = self.create_publisher(CameraInfo, INFO, rel)
        self.create_subscription(CompressedImage, REC_RGB, lambda m: self.image(m, self.prgb, cv2.IMREAD_COLOR, 'bgr8', 3), rel)
        self.create_subscription(CompressedImage, REC_DEPTH, lambda m: self.image(m, self.pdepth, cv2.IMREAD_UNCHANGED, '16UC1', 2), rel)
        self.create_subscription(CameraInfo, REC_INFO, self.pinfo.publish, rel)
        # 시험 중 rtabmap 이 함께 돌았던 기록에는 map→odom 이 들어 있다. 재생 때는 새 rtabmap 이 map TF 의 유일한 발행자여야 한다.
        self.ptf = self.create_publisher(TFMessage, '/tf', 100)
        self.create_subscription(TFMessage, '/tf_bag', self.on_tf, 100)

    def on_tf(self, m):
        keep = [t for t in m.transforms if t.header.frame_id.lstrip('/') != 'map'
                and not (self.drop_odom_tf and t.header.frame_id.lstrip('/') == 'odom')]
        if keep:
            self.ptf.publish(TFMessage(transforms=keep))

    def image(self, m, pub, mode, encoding, bpp):
        a = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), mode)
        if a is None:
            self.get_logger().error('압축 해제 실패')
            return
        pub.publish(Image(header=m.header, height=a.shape[0], width=a.shape[1], encoding=encoding, step=a.shape[1] * bpp, data=a.tobytes()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['record', 'restore'])
    ap.add_argument('--hz', type=float, default=5.0)
    ap.add_argument('--jpeg', type=int, default=90)
    ap.add_argument('--crop-top', action='store_true')
    ap.add_argument('--drop-odom-tf', action='store_true')
    a, ros = ap.parse_known_args()
    if not 0.5 <= a.hz <= 30:
        raise SystemExit('--hz 는 0.5~30')
    rclpy.init(args=ros)
    node = Record(a.hz, a.jpeg, a.crop_top) if a.mode == 'record' else Restore(a.drop_odom_tf)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
