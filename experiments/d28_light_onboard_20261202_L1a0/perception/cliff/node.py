#!/usr/bin/env python3
"""[Claude-05 12-02] 낙하 위험 감지 노드(**선택 기능**, 기본 launch에 없음, 실차 미적용). light_depth와 같은 depth image·camera_info·TF.
발행: /cliff/status(JSON state OK|DROP|UNKNOWN, code), /cliff/stop(Bool, OK가 아니면 true) 10 Hz.
publish_estop:=true 일 때만 stop 동안 기존 /safety/estop 에 true를 낸다(안전 노드가 래치, 해제는 기존 /safety/reset 절차).
기동 직후·영상 없음·TF 없음·처리 실패는 모두 UNKNOWN. OK 복귀는 연속 recover_frames장 뒤.
실행: python3 -m cliff.node  (cwd = perception)"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from light_depth.core import depth_to_metres

from .core import DROP, OK, UNKNOWN, CliffChecker, CliffSettings

SETTINGS = ('x_near', 'x_far', 'half_width', 'x_cells', 'y_cells', 'floor_band', 'drop_depth', 'drop_fraction', 'known_fraction',
            'min_range', 'stride', 'min_cell_pixels')


class CliffNode(Node):
    def __init__(self):
        super().__init__('cliff_check')
        defaults = CliffSettings().__dict__
        for name in SETTINGS:
            self.declare_parameter(name, defaults[name])
        for name, value in (('image_topic', '/camera/depth/image_raw'), ('info_topic', '/camera/depth/camera_info'),
                            ('base_frame', 'base_footprint'), ('processing_hz', 8.0), ('data_timeout_sec', 0.38),
                            ('missing_sec', 0.5), ('recover_frames', 4), ('publish_estop', False)):
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        self.settings = CliffSettings(**{n: p(n) for n in SETTINGS})
        hz, self.timeout, self.missing = float(p('processing_hz')), float(p('data_timeout_sec')), float(p('missing_sec'))
        if not (all(math.isfinite(v) and v > 0 for v in (hz, self.timeout, self.missing)) and int(p('recover_frames')) >= 1):
            raise ValueError('INVALID_CLIFF_SETTINGS')
        self.period, self.base, self.recover = 1.0 / hz, p('base_frame'), int(p('recover_frames'))
        self.next_due, self.info, self.checker, self.key, self.last_stamp = 0.0, None, None, None, None
        self.result = {'state': UNKNOWN, 'code': 'STARTING'}
        self.last_frame, self.good = None, 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        sensor = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.status = self.create_publisher(String, '/cliff/status', 10)
        self.stop_pub = self.create_publisher(Bool, '/cliff/stop', 10)
        self.estop = self.create_publisher(Bool, '/safety/estop', 1) if p('publish_estop') is True else None
        self.create_subscription(CameraInfo, p('info_topic'), lambda m: setattr(self, 'info', m), sensor)
        self.create_subscription(Image, p('image_topic'), self.on_raw, sensor, raw=True)
        self.create_timer(0.1, self.publish)

    def on_raw(self, blob):
        now = time.monotonic()
        if now < self.next_due - 0.005:
            return
        self.next_due = max(self.next_due + self.period, now + self.period * 0.5)
        try:
            result = self.check(deserialize_message(blob, Image))
        except (ValueError, TransformException) as exc:
            result = {'state': UNKNOWN, 'code': 'CLIFF_INPUT_OR_TF_ERROR', 'message': str(exc)[:160]}
        self.last_frame = time.monotonic()
        # 위험·판단 불가는 즉시, 정상 복귀는 연속으로 확인한 뒤
        self.good = self.good + 1 if result['state'] == OK else 0
        if result['state'] != OK or self.good >= self.recover:
            self.result = result
        elif self.result['state'] == OK:
            self.result = result
        self.publish()

    def check(self, m):
        if self.info is None:
            raise ValueError('NO_CAMERA_INFO')
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if not (-0.2 <= age <= self.timeout) or (self.last_stamp is not None and stamp <= self.last_stamp):
            raise ValueError('STALE_OR_REPEATED_STAMP age=%.3f' % age)
        self.last_stamp = stamp
        tr = self.tf.lookup_transform(self.base, m.header.frame_id, rclpy.time.Time()).transform
        q, t = tr.rotation, tr.translation
        key = (tuple(self.info.k), m.width, m.height, t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        if key != self.key:
            if (self.info.width, self.info.height) != (m.width, m.height):
                raise ValueError('CAMERA_INFO_SIZE_MISMATCH')
            self.checker, self.key = CliffChecker(self.info.k, m.width, m.height, tr, self.settings), key
        out = self.checker.evaluate(depth_to_metres(m.data, m.width, m.height, m.step, m.encoding, bool(m.is_bigendian)))
        out['code'] = {OK: 'FLOOR_OK', DROP: 'DROP_DETECTED', UNKNOWN: 'FLOOR_NOT_CONFIRMED'}[out['state']]
        return out

    def publish(self):
        result = dict(self.result)
        if self.last_frame is None or time.monotonic() - self.last_frame > self.missing:
            result = {'state': UNKNOWN, 'code': 'SENSOR_MISSING'}
            self.good = 0
            if self.last_frame is not None:
                self.result = result
        stop = result['state'] != OK
        self.status.publish(String(data=json.dumps(result)))
        self.stop_pub.publish(Bool(data=stop))
        if stop and self.estop is not None:
            self.estop.publish(Bool(data=True))


def main():
    rclpy.init()
    node = CliffNode()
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
