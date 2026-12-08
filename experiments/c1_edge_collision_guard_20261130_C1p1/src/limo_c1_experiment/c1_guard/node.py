"""로컬 LaserScan·바퀴 odom·고정 TF를 받아 C1 판단만 발행하는 격리 노드."""

import math
import os
import secrets
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from limo_c1_experiment.msg import C1Evidence, C1Request

from .geometry import Trial, assess, prepare_scan
from .protocol import EVIDENCE_TTL, FUTURE_TOLERANCE, MS, REQUEST_TTL, FreshInput, requested_window, stamp_ns

TRIAL = Trial()
LATEST = QoSProfile(depth=1)
SENSOR = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
STATIC = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATIC_EDGES = {("base_footprint", "base_link"), ("base_link", "laser_link")}
SCAN_AGE = int(TRIAL.scan_age * 1_000 * MS)
ODOM_AGE = int(TRIAL.odom_age * 1_000 * MS)


def motion_components(twist):
    values = (twist.linear.x, twist.linear.y, twist.linear.z,
              twist.angular.x, twist.angular.y, twist.angular.z)
    if not all(map(math.isfinite, values)):
        return None
    if max(abs(values[i]) for i in (1, 2, 3, 4)) > 0.01:
        return None
    if abs(values[0]) > TRIAL.max_v or abs(values[5]) > TRIAL.max_w:
        return None
    return values[0], values[5]


class CollisionGuard(Node):
    def __init__(self):
        super().__init__("c1_collision_guard", start_parameter_services=False)
        if not self.get_namespace().startswith("/c1_trial") or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
            raise RuntimeError("C1 prototype requires a /c1_trial namespace and ROS_LOCALHOST_ONLY=1")
        self.guard_boot = secrets.randbits(64) or 1
        self.scan = FreshInput()
        self.odom = FreshInput()
        self.tf_buffer = Buffer()
        self.static_edges = {}
        self.static_fault = False
        self.pending = None
        self.last_request_time = 0
        self.result = self.create_publisher(C1Evidence, "evidence", LATEST)
        self.create_subscription(LaserScan, "scan", self.on_scan, SENSOR)
        self.create_subscription(Odometry, "odom", self.on_odom, SENSOR)
        self.create_subscription(TFMessage, "tf_static", self.on_static, STATIC)
        self.create_subscription(C1Request, "request", self.on_request, LATEST)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        # QoS depth 1과 이 타이머가 오래된 요청 대기열과 과부하 시 연산량을 제한한다.
        self.create_timer(0.02, self.evaluate, clock=self.steady)

    def now(self):
        return self.get_clock().now().nanoseconds

    def on_scan(self, msg):
        ros_now, steady = self.now(), time.monotonic_ns()
        stamp = stamp_ns(msg.header.stamp)
        count = len(msg.ranges)
        if not (
            msg.header.frame_id == "laser_link" and 2 <= count <= TRIAL.max_samples
            and math.isfinite(msg.scan_time) and 0.0 < msg.scan_time <= TRIAL.scan_age
            and math.isfinite(msg.time_increment) and 0.0 <= msg.time_increment
            and (count - 1) * msg.time_increment <= msg.scan_time + 0.005
            and stamp + int((count - 1) * msg.time_increment * 1e9) <= ros_now + FUTURE_TOLERANCE
        ):
            self.scan.data = None
            return
        # 스캔 변환은 요청 시에만 실행한다. 최신 메시지를 저장하고 깊은 스캔 대기열을 만들지 않는다.
        self.scan.update(msg, stamp, ros_now, steady, SCAN_AGE)

    def on_odom(self, msg):
        planar = motion_components(msg.twist.twist)
        if msg.header.frame_id != "odom" or msg.child_frame_id not in ("base_footprint", "base_link") or planar is None:
            self.odom.data = None
            return
        self.odom.update(planar, stamp_ns(msg.header.stamp), self.now(), time.monotonic_ns(), ODOM_AGE)

    def on_static(self, msg):
        # 이 경로에는 동적 /tf, odom→base, Central이 참여하지 않는다. 고정 장착 변환만 허용한다.
        for item in msg.transforms:
            key = item.header.frame_id, item.child_frame_id
            if key not in STATIC_EDGES:
                continue
            p, q = item.transform.translation, item.transform.rotation
            values = p.x, p.y, p.z, q.x, q.y, q.z, q.w
            if not all(map(math.isfinite, values)) or max(map(abs, values[:3])) > 1.0:
                self.static_fault = True
                continue
            if abs(math.hypot(*values[3:]) - 1) > 1e-4 or max(abs(q.x), abs(q.y)) > 1e-4:
                self.static_fault = True
                continue
            # v6e의 /odom은 base_link 기준이다. 두 base 프레임의 평면 원점과 축이 같아야
            # 바퀴 odom 속도를 base_footprint 속도로 해석할 수 있다. 높이 차이만 허용한다.
            if key == ("base_footprint", "base_link") and max(abs(p.x), abs(p.y), abs(q.z)) > 1e-4:
                self.static_fault = True
                continue
            if key in self.static_edges:
                if self.static_edges[key] != values:
                    self.static_fault = True
                continue
            self.static_edges[key] = values
            self.tf_buffer.set_transform_static(item, "c1_static_trial")

    def on_request(self, msg):
        # Gate 재시작은 새 임의 부팅 ID를 사용하되, 같은 호스트의 steady 시계는 계속 증가한다.
        now = time.monotonic_ns()
        if self.last_request_time < msg.issued_steady_ns <= now:
            self.last_request_time = msg.issued_steady_ns
            self.pending = msg

    def evaluate(self):
        request, self.pending = self.pending, None
        if request is None:
            return
        start = time.monotonic_ns()
        ros_now = self.now()
        result = C1Evidence(gate_boot=request.gate_boot, motion_epoch=request.motion_epoch,
                            request_id=request.request_id, guard_boot=self.guard_boot,
                            request_steady_ns=request.issued_steady_ns, reason="REQUEST_INVALID")
        window = requested_window(request)
        scan_dead = self.scan.deadline(ros_now, start, SCAN_AGE)
        odom_dead = self.odom.deadline(ros_now, start, ODOM_AGE)
        until = min(scan_dead, odom_dead, request.issued_steady_ns + REQUEST_TTL, start + EVIDENCE_TTL)
        if not (request.gate_boot and request.motion_epoch and request.request_id
                and start < request.issued_steady_ns + REQUEST_TTL and window.valid(TRIAL)):
            pass
        elif scan_dead <= start:
            result.reason = "SCAN_MISSING_OR_STALE"
        elif odom_dead <= start:
            result.reason = "ODOM_MISSING_OR_STALE"
        else:
            result.scan_stamp_ns, result.odom_stamp_ns = self.scan.stamp, self.odom.stamp
            result.reason = self.check_geometry(window)
        end = time.monotonic_ns()
        # 연산 도중 입력이 만료되거나 로컬 ROS 시계가 크게 바뀌면 CLEAR로 내보내지 않는다.
        ros_end = self.now()
        until = min(until, self.scan.deadline(ros_end, end, SCAN_AGE), self.odom.deadline(ros_end, end, ODOM_AGE))
        if result.reason == "CLEAR":
            if end < until:
                result.valid_until_steady_ns = until
            else:
                result.reason = "EVIDENCE_EXPIRED"
        result.processing_ns = end - start
        self.result.publish(result)

    def check_geometry(self, window):
        if self.static_fault or self.static_edges.keys() != STATIC_EDGES:
            return "TF_INVALID"
        try:
            tf = self.tf_buffer.lookup_transform("base_footprint", "laser_link",
                                                 Time(nanoseconds=self.scan.stamp)).transform
        except TransformException:
            return "TF_INVALID"
        p, q = tf.translation, tf.rotation
        yaw = math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z ** 2)
        msg = self.scan.data
        rays = prepare_scan(msg.ranges, msg.angle_min, msg.angle_max, msg.angle_increment,
                            msg.range_min, msg.range_max, TRIAL)
        return assess(rays, (p.x, p.y, yaw), window, *self.odom.data, TRIAL)


def main():
    rclpy.init()
    node = None
    try:
        node = CollisionGuard()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
