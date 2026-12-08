#!/usr/bin/env python3
"""[Claude-06 12-02 후보] /odom·/imu → 검사 → /localization/odom_gated·/localization/imu_gated(robot_localization 입력).
[출력] /localization/status(JSON 2 Hz: 입력 건강·거부 계수·EKF 출력 유한성). 속도 명령·TF를 내지 않는다."""
import json
import math
import sys
import time
import uuid
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from slam_toolbox.srv import Pause
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ekf_input_gate_core as core                                    # noqa: E402
import validity as valid_logic                                        # noqa: E402
import map_digest                                                     # noqa: E402

BASE = 'base_footprint'
# 시작 탐침: 이 시간 동안은 EKF에 아무것도 넘기지 않고 EKF 출력이 있는지만 듣는다.
# 학습 메모: EKF는 입력을 받기 전에는 출력하지 않는다. 그러므로 넘기기 전에 출력이 들리면 EKF가 먼저 돌고 있었다(=관문이 재시작됨).
# 바로 넘기면 DDS 연결 순서에 따라 이 구분을 놓친다(격리 시험 loc_v2/runs/e2e_a1에서 실제로 놓쳤다).
STARTUP_PROBE_S = 2.0


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class EkfInputGate(Node):
    def __init__(self):
        super().__init__('ekf_input_gate')
        self.gate = core.Gate()
        rel = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_odom = self.create_publisher(Odometry, '/localization/odom_gated', rel)
        self.pub_imu = self.create_publisher(Imu, '/localization/imu_gated', rel)
        self.pub_status = self.create_publisher(String, '/localization/status', QoSProfile(depth=1))
        self.create_subscription(Odometry, '/odom', self.on_odom, rel)
        self.create_subscription(Imu, '/imu', self.on_imu, rel)          # limo_base는 Reliable로 발행
        self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, rel)
        self.ekf_bad = 0
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.5, self.tick, clock=steady)
        # [UART 복구] 위치 유효성: 입력 공백이 생기면 래치하고, SLAM이 있으면 새 측정 처리를 멈춰 지도를 지킨다.
        # require_operator_check: 입력 단절 뒤 지도 기반 위치는 사람의 눈 확인까지 받아야 VALID(기본 true, 닫는 방향)
        # [12-04] require_map_identity(저장 지도 NAV에서 true): 복구 증거를 map_server가 실제로 내는 지도 내용에 묶는다
        self.require_map = bool(self.declare_parameter('require_map_identity', False).value)
        self.validity = valid_logic.Validity(require_operator=bool(self.declare_parameter('require_operator_check', True).value),
                                             require_map=self.require_map)
        self.map_seen = None
        if self.require_map:
            self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.boot = uuid.uuid4().hex[:12]      # 관문 재시작을 구독자가 알아채게 한다(회차 번호가 다시 0이 되므로)
        self.forwarded = False
        self.started = time.monotonic()
        self.pose_view = None
        self.slam_ident = None
        self.slam_paused = None            # 무효가 된 SLAM 인스턴스가 '처리 정지'로 확인됐는가(None: 해당 없음/미확인)
        self.pause_busy_until = 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.create_subscription(String, '/localization/confirm', lambda m: self.on_evidence(m, 'confirm'), 10)
        self.create_subscription(String, '/localization/operator_check', lambda m: self.on_evidence(m, 'operator'), 10)
        self.pause_cli = self.create_client(Pause, '/slam_toolbox/pause_new_measurements')
        self.param_cli = self.create_client(GetParameters, '/slam_toolbox/get_parameters')
        self.create_timer(0.1, self.watch, clock=steady)
        self.create_timer(0.5, self.find_slam, clock=steady)

    def on_odom(self, m):
        t = m.twist.twist
        v = self.gate.wheel(m.header.frame_id, m.child_frame_id, ns(m.header.stamp), self.get_clock().now().nanoseconds, time.monotonic(),
                            t.linear.x, t.linear.y, t.angular.z)
        if v is None:
            return
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, 'odom', BASE
        o.twist.twist.linear.x, o.twist.twist.linear.y = v['vx'], v['vy']
        cov = [0.0] * 36
        cov[0], cov[7] = v['var_vx'], v['var_vy']
        for i in (14, 21, 28, 35):
            cov[i] = 1.0
        o.twist.covariance = cov
        o.pose.covariance = [1.0e3 if i % 7 == 0 else 0.0 for i in range(36)]     # 위치는 쓰지 않는다
        o.pose.pose.orientation.w = 1.0
        self.validity.moved(math.hypot(t.linear.x, t.linear.y), t.angular.z)
        if self.probing():
            return
        self.forwarded = True
        self.pub_odom.publish(o)

    def on_imu(self, m):
        v = self.gate.imu(m.header.frame_id, ns(m.header.stamp), self.get_clock().now().nanoseconds, time.monotonic(), m.angular_velocity.z)
        if v is None:
            return
        o = Imu()
        o.header.stamp, o.header.frame_id = m.header.stamp, BASE
        o.angular_velocity.z = v['wz']
        o.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, v['var_wz']]
        o.orientation_covariance[0] = -1.0
        o.linear_acceleration_covariance[0] = -1.0
        o.orientation.w = 1.0
        if self.probing():
            return
        self.forwarded = True
        self.pub_imu.publish(o)

    def probing(self):
        return time.monotonic() - self.started < STARTUP_PROBE_S

    def on_map(self, m):
        self.map_seen = map_digest.digest(m)
        self.check_map()

    def check_map(self):
        # 발행자가 정확히 하나일 때만 그 지문을 인정한다(둘 이상이면 어느 지도인지 모른다, 없으면 latched 값은 옛것이다)
        if self.require_map:
            self.validity.map(self.map_seen if self.count_publishers('/map') == 1 else None)

    def on_initialpose(self, m):
        self.check_map()
        p, q = m.pose.pose.position, m.pose.pose.orientation
        values = (p.x, p.y, q.z, q.w, *m.pose.covariance)
        ok = all(math.isfinite(v) for v in values) and abs(math.hypot(q.z, q.w) - 1.0) < 0.05
        if self.validity.initial_pose(time.monotonic(), self.get_clock().now().nanoseconds, ns(m.header.stamp), m.header.frame_id, ok):
            self.pose_view = [round(p.x, 3), round(p.y, 3), round(2 * math.atan2(q.z, q.w), 3)]
        elif self.validity.state == valid_logic.INVALID:
            self.get_logger().warning(f'초기 위치를 복구 증거로 받지 않음(need={self.validity.need(time.monotonic())})')
        self.publish_status()

    def on_evidence(self, m, kind):
        try:
            d = json.loads(m.data)
            epoch, stamp, boot = d['epoch'], d['pose_stamp_ns'], d['gate_boot']
        except (ValueError, KeyError, TypeError):
            return
        if boot != self.boot or type(epoch) is not int or type(stamp) is not int:
            return
        now = time.monotonic()
        self.check_map()
        ident = d.get('map_digest') if isinstance(d.get('map_digest'), str) else None
        if kind == 'confirm':
            self.validity.confirm(now, epoch, stamp, d.get('status'), ident)
        elif not self.validity.operator(now, epoch, stamp, ident):
            self.get_logger().warning('운용자 확인을 받지 않음(AMCL 확정 전이거나 회차·위치·지도가 다름)')

    def on_ekf(self, m):
        if not self.forwarded:          # 이 관문이 아직 아무것도 넘기지 않았는데 EKF가 출력 중 = EKF가 먼저 돌고 있었다
            self.validity.restart()
        p, q, t = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w, t.linear.x, t.angular.z, *m.pose.covariance, *m.twist.covariance)):
            self.ekf_bad += 1

    def find_slam(self):
        # /map 발행 endpoint의 GID가 바뀌면 SLAM이 새로 뜬 것(빈 지도)이다. map_server의 /map은 SLAM으로 치지 않는다.
        found = [bytes(i.endpoint_gid).hex() for i in self.get_publishers_info_by_topic('/map') if i.node_name == 'slam_toolbox']
        self.slam_ident = found[0] if len(found) == 1 else None

    def watch(self):
        if self.probing():                 # 탐침이 끝나기 전에는 VALID를 선언하지 않는다
            return
        self.check_map()
        now = time.monotonic()
        ages = {k: (None if k not in self.gate.last_rx else now - self.gate.last_rx[k]) for k in ('wheel', 'imu')}
        before = self.validity.state
        state = self.validity.step(now, ages, self.slam_ident, self.ekf_bad == 0, self.get_clock().now().nanoseconds)
        if state != before:
            text = f'localization {before} -> {state} {self.validity.reason} need={self.validity.need(now)}'
            if state == valid_logic.INVALID:
                self.get_logger().error(text)
                self.slam_paused = False if self.validity.slam_at_loss is not None else None
            else:
                self.get_logger().info(text)
                self.slam_paused = None
            self.publish_status()                      # 상태 변화는 곧바로 알린다
        if state == valid_logic.INVALID and self.slam_paused is False and self.slam_ident == self.validity.slam_at_loss and now >= self.pause_busy_until:
            self.pause_slam(now)

    def pause_slam(self, now):
        """slam_toolbox의 pause_new_measurements는 '뒤집기' 서비스다 → 먼저 매개변수로 지금 상태를 읽고, 안 멈췄을 때만 부른다."""
        if not (self.param_cli.service_is_ready() and self.pause_cli.service_is_ready()):
            return
        self.pause_busy_until = now + 1.0

        def on_param(f):
            res = None if f.exception() else f.result()
            if res is None or len(res.values) != 1:
                return
            if res.values[0].bool_value:
                self.slam_paused = True
                self.get_logger().warning('SLAM new measurements paused (확인)')
                self.pause_busy_until = 0.0
                self.publish_status()
                return
            self.pause_cli.call_async(Pause.Request()).add_done_callback(lambda _f: setattr(self, 'pause_busy_until', 0.0))

        self.param_cli.call_async(GetParameters.Request(names=['paused_new_measurements'])).add_done_callback(on_param)

    def tick(self):
        self.publish_status()

    def publish_status(self):
        ok, reasons = self.gate.health(time.monotonic())
        self.pub_status.publish(String(data=json.dumps({'ok': ok and self.ekf_bad == 0, 'reasons': reasons, 'ekf_nonfinite_outputs': self.ekf_bad,
                                                        'localization': self.validity.state, 'localization_reason': self.validity.reason,
                                                        'localization_need': self.validity.need(time.monotonic()), 'localization_boot': self.boot,
                                                        'localization_pose_stamp': self.validity.pose_stamp, 'localization_pose': self.pose_view if self.validity.pose_stamp else None, 'localization_epoch': self.validity.epoch, 'localization_map_required': self.require_map, 'localization_map_digest': self.validity.map_ident, 'slam_paused': self.slam_paused,
                                                        'counts': self.gate.counts})))


def main():
    rclpy.init()
    node = EkfInputGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
