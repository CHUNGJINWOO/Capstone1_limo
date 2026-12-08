"""토픽 경계에서 센서, 원본 Edge 추정치, TF를 검증해 Central 소비자에게 전달한다."""
import argparse
from array import array
import math
from collections import Counter
from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
import signal
import time
import uuid

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError  # noqa: E402  [V3c]
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, CameraInfo, LaserScan, PointCloud2, PointField
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from central_core import Fence, normalized, stamp_ns, xyz
from ekf_adapter_core import OutputGuard

ROOT = Path(__file__).resolve().parent
STATIC_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def normalizer(source):
    spec = spec_from_file_location('field_scan_normalizer_core', source)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.normalize


class Ingress(Node):
    def __init__(self, config, mode, scan_core, ekf=False):
        super().__init__('d3_ingress')
        # [EKF 후보] 켜면 Edge ICP odom은 /d5/icp_odom(EKF 입력)으로만 내고, /odom_nav2·TF는 EKF 출력을 검사해 낸다(TF 발행자는 계속 이 노드 하나).
        self.ekf = OutputGuard() if ekf else None
        self.ekf_last_out = None
        self.ekf_degenerate = False
        self.config = config
        self.mode = mode
        self.central_session = uuid.uuid4().hex
        self.normalize = scan_core
        self.fence = Fence()
        self.stats = Counter()
        self.depth = {}
        self.info = {}
        self.static_frames = {}
        self.pending_static = None
        self.last_wall = None
        self.first_input_rejections = {}
        # [V3] 차단 사유는 기록만 한다(종료하지 않음). 사유가 바뀔 때 한 번씩 로그를 남긴다.
        self.stop_reason = None
        self.logged_block = 'WAIT_EDGE_SESSION'
        self.last_rejected_scan_frame = None  # D3-R-04: 상태 JSON으로 노출해 원인(어떤 frame_id가 왔는지)을 진단한다
        self.types = {
            'depth': Image, 'camera_info': CameraInfo, 'scan': LaserScan,
            'odom': Odometry, 'tf': TFMessage, 'static': TFMessage, 'session': String,
            'cloud': PointCloud2, 'scan_raw': LaserScan, 'scan_slam': LaserScan, 'state': String,
        }
        self.pub = {
            key: self.create_publisher(self.types[key], topic, self.qos(key))
            for key, topic in config['outputs'].items()
        }
        self.enable_depth = self.declare_parameter('enable_depth', True).value
        for key, topic in config['inputs'].items():
            if not self.enable_depth and key in ('depth', 'camera_info'):
                continue
            self.create_subscription(self.types[key], topic, self.callback(key), self.qos(key))
        self.create_subscription(String, '/d3/central/tf_fault', self.on_tf_fault, STATIC_QOS)
        if self.ekf is not None:
            self.icp_pub = self.create_publisher(Odometry, '/d5/icp_odom', QoSProfile(depth=20))
            self.create_subscription(Odometry, '/d5/ekf/odom', self.on_ekf_odom, QoSProfile(depth=20))
            self.create_subscription(String, '/d5/ekf/health', self.on_ekf_health, QoSProfile(depth=1))
        self.create_timer(0.2, self.status, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    @staticmethod
    def qos(key):
        if key in ('static', 'session', 'state'):
            return STATIC_QOS
        if key == 'odom':
            return QoSProfile(depth=20)
        if key == 'tf':
            return QoSProfile(depth=100)
        return qos_profile_sensor_data

    def gated(self, stream, header, family=None):
        reason = self.fence.accept(stream, stamp_ns(header), self.get_clock().now().nanoseconds,
                                   self.config['limits_ms'][family or stream] * 1_000_000)
        if reason:
            self.stats[f'{stream}:{reason}'] += 1
            # 개별 입력 오류는 즉시 latch하지 않는다. 이후 스트림이 실제로 stale이면 첫 단서를 함께 보존한다.
            if reason in ('PRE_EPOCH', 'STALE', 'FUTURE', 'NON_MONOTONIC'):
                self.first_input_rejections.setdefault(stream, reason)
        else:
            self.first_input_rejections.pop(stream, None)
        return reason is None

    def callback(self, key):
        # ROS 콜백의 시그니처를 인수 하나로 고정한다. MessageInfo는 TF 감시에서만 쓴다.
        def receive(msg):
            getattr(self, 'on_' + key)(msg)
        return receive

    def on_session(self, msg):
        try:
            ok = self.fence.edge_state(json.loads(msg.data))
        except (ValueError, AttributeError):
            self.stats['INVALID_EDGE_STATE'] += 1
            return
        self.last_wall = time.monotonic()
        if ok and self.pending_static is not None:
            cached, self.pending_static = self.pending_static, None
            self.on_static(cached)

    def on_scan(self, msg):
        if msg.header.frame_id != 'laser_link':
            # [D3-R-04 수정] 잘못된 좌표계의 scan을 조용히 버리지 않는다.
            # frame_id를 'laser_link'로 덮어써서 받아주면 TF(센서 마운트)가 맞지 않는 거리 데이터를 지도·장애물에 섞게 되므로
            # 절대 허용/수정하지 않는다. 대신 (1) 관측 가능한 카운터, (2) 마지막으로 거부된 frame_id, (3) 차단 사유를 남긴다.
            # 차단 후 종료는 status()→main 루프가 정상 순서로 수행한다(D3-R-01).
            self.stats['SCAN_FRAME_ID_MISMATCH'] += 1
            self.last_rejected_scan_frame = msg.header.frame_id
            self.fence.stop('SCAN_FRAME_ID_MISMATCH')
            return
        if not self.gated('scan', msg.header):
            return
        try:
            result = normalized(msg, self.normalize)
        except ValueError as exc:
            self.stats[str(exc)] += 1
            return
        self.pub['scan_raw'].publish(msg)
        for name in ('angle_min', 'angle_max', 'angle_increment', 'time_increment', 'ranges', 'intensities'):
            setattr(msg, name, result[name])
        self.pub['scan_slam'].publish(msg)
        self.stats['scan_out'] += 1

    def on_odom(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_footprint'):
            self.stats['ODOM_FRAME'] += 1
            self.first_input_rejections.setdefault('odom', 'ODOM_FRAME')
            return
        if self.gated('odom', msg.header):
            if self.ekf is not None:
                self.icp_pub.publish(msg)
                self.stats['icp_to_ekf'] += 1
                return
            self.pub['odom'].publish(msg)
            self.stats['odom_out'] += 1

    def on_tf(self, msg):
        for transform in msg.transforms:
            if (transform.header.frame_id, transform.child_frame_id) != ('odom', 'base_footprint'):
                self.stats['TF_EDGE_REJECTED'] += 1
            elif self.gated('tf', transform.header):
                if self.ekf is not None:
                    self.stats['tf_edge_held_for_ekf'] += 1
                    continue
                self.pub['tf'].publish(TFMessage(transforms=[transform]))
                self.stats['tf_out'] += 1

    def on_ekf_health(self, msg):
        try:
            value = json.loads(msg.data)
            self.ekf.health(value['ok'] is True, time.monotonic())
            self.ekf_degenerate = bool(value.get('degenerate'))
        except (ValueError, KeyError, TypeError, AttributeError):
            self.stats['INVALID_EKF_HEALTH'] += 1

    def on_ekf_odom(self, msg):
        """[EKF 후보] Fence가 열려 있고 입력이 건강할 때만 EKF 출력을 /odom_nav2와 odom→base_footprint TF로 낸다."""
        if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_footprint'):
            self.stats['EKF_FRAME'] += 1
            return
        if self.fence.identity is None or self.fence.block is not None or not self.gated('ekf', msg.header, 'odom'):
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        reason = self.ekf.check(stamp_ns(msg.header), p.x, p.y, yaw, time.monotonic())
        if reason:
            self.stats[reason] += 1
            if reason == 'EKF_JUMP':
                self.fence.stop('EKF_JUMP')
            return
        transform = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = p.x, p.y, p.z
        transform.transform.rotation = q
        self.pub['odom'].publish(msg)
        self.pub['tf'].publish(TFMessage(transforms=[transform]))
        self.ekf_last_out = self.get_clock().now().nanoseconds
        self.stats['odom_out'] += 1
        self.stats['tf_out'] += 1

    def on_static(self, msg):
        if self.fence.identity is None:
            self.pending_static = msg
            return
        if self.fence.block:
            return
        for t in msg.transforms:
            if not t.header.frame_id or not t.child_frame_id or {t.header.frame_id, t.child_frame_id} & {'map', 'odom'}:
                self.stats['STATIC_EDGE_REJECTED'] += 1
                continue
            prev = self.static_frames.get(t.child_frame_id)
            if prev is not None and (prev.header.frame_id != t.header.frame_id or prev.transform != t.transform):
                self.fence.stop('STATIC_CALIBRATION_CHANGED')
                return
            self.static_frames[t.child_frame_id] = t
        self.pub['static'].publish(TFMessage(transforms=list(self.static_frames.values())))

    def on_tf_fault(self, notice):
        self.fence.stop(notice.data)

    def on_depth(self, frame):
        if self.gated('depth', frame.header):
            self.pair(frame, self.depth, self.info)

    def on_camera_info(self, frame):
        if self.gated('camera_info', frame.header, 'depth'):
            self.pair(frame, self.info, self.depth)

    def pair(self, frame, own, other):
        stamp = stamp_ns(frame.header)
        own[stamp] = frame
        for cache in (own, other):
            for key in sorted(cache)[:-5]:
                del cache[key]
                self.stats['PAIR_MISS'] += 1
        if stamp not in other:
            return
        depth, info = self.depth.pop(stamp), self.info.pop(stamp)
        if self.get_clock().now().nanoseconds - stamp > self.config['limits_ms']['depth'] * 1_000_000:
            self.stats['PAIR_STALE'] += 1
            return
        try:
            points, version = xyz(depth, info)
        except ValueError as exc:
            self.stats[str(exc)] += 1
            return
        if self.fence.calibration not in (None, version):
            self.fence.stop('CAMERA_INFO_CHANGED')
            return
        self.fence.calibration = version
        data = array('B', points.tobytes())
        cloud = PointCloud2(header=depth.header, width=depth.width, height=depth.height,
                            point_step=16, row_step=16 * depth.width, fields=[
                                PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
                                for name, offset in (('x', 0), ('y', 4), ('z', 8))
                            ], data=data)
        self.pub['camera_info'].publish(info)
        self.pub['depth'].publish(depth)
        self.pub['cloud'].publish(cloud)
        self.stats['xyz_out'] += 1

    def status(self):
        now = self.get_clock().now().nanoseconds
        if self.last_wall is not None and (time.monotonic() - self.last_wall) * 1000 > self.config['limits_ms']['heartbeat']:
            self.fence.stop('EDGE_HEARTBEAT_LOST', now)
        ages = {key: (now - self.fence.last[key]) / 1_000_000 if key in self.fence.last else None
                for key in ('scan', 'odom', 'tf', 'depth')}
        if not getattr(self, 'enable_depth', True):
            ages.pop('depth')
        unavailable = [f'{key.upper()}_MISSING_OR_STALE' for key, age in ages.items()
                       if age is None or age < -20 or age > self.config['limits_ms'][key]]
        ekf_status = None
        if self.ekf is not None:                     # [EKF 후보] 출력이 끊기면 주행 입력이 최신이 아니라고 알린다
            age = None if self.ekf_last_out is None else (now - self.ekf_last_out) / 1_000_000
            ekf_status = {'output_age_ms': age, 'health_ok': self.ekf.health_ok, 'degenerate': self.ekf_degenerate}
            if age is None or age > self.config['limits_ms']['odom']:
                unavailable.append('EKF_OUTPUT_MISSING_OR_STALE')
        if self.fence.identity is not None:
            late = any(ages[k] is not None and ages[k] > self.config['limits_ms'][k] for k in ('scan', 'odom', 'tf'))
            if late:
                self.fence.stop('EDGE_INPUT_STALE', now)
        # Fence의 첫 차단 사유와 개별 진단을 따로 전달한다. 후속 stale은 원인을 덮어쓰지 않는다.
        self.pub['state'].publish(String(data=json.dumps({
            # 프로세스 재시작과 Edge 부팅은 서로 다른 식별자다. 센서 수신은 승인 상태를 바꾸지 않는다.
            'profile': self.mode, 'central_session': self.central_session,
            'edge_session': self.fence.identity, 'edge_boot_id': self.fence.boot_id, 'age_ms': ages,
            'camera_info_version': self.fence.calibration, 'counts': self.stats,
            'block_reasons': ['OFFLINE_PROFILE_NO_MOTION', *([self.fence.block] if self.fence.block else []), *unavailable],
            'last_rejected_scan_frame_id': self.last_rejected_scan_frame,
            'primary_block_reason': self.fence.block if self.fence.block != 'WAIT_EDGE_SESSION' else None,
            'first_input_rejections': self.first_input_rejections,
            'sensor_input_fresh': not unavailable and self.fence.block is None,
            # [V3] Fence 관측: 연속성 세대(= edge_session[1]), 재동기 중 여부, 회복 불가 차단 여부, 사유별 끊김 횟수
            'fence': {'continuity': self.fence.continuity, 'resyncing': self.fence.resync_since is not None,
                      'hard_blocked': self.fence.hard_blocked(), 'interruptions': dict(self.fence.interruptions)},
            'motion_allowed': False, 'drive_authority': False,
            **({} if ekf_status is None else {'ekf': ekf_status}),
        })))
        # [V3 구조 정리] 차단은 주행 차단(sensor_input_fresh=false, block_reasons)으로만 전달하고 프로세스를 종료하지 않는다.
        # 이전에는 여기서 stop_reason을 정해 종료값 3으로 끝냈고, launch 가드가 SLAM·Nav2를 포함한 Central 그래프 전체를 닫았다.
        if self.fence.block != self.logged_block:
            if self.fence.block not in (None, 'WAIT_EDGE_SESSION'):
                self.get_logger().error(f'Fence 차단: {self.fence.block} (회복 불가={self.fence.hard_blocked()}), 입력 진단: {self.first_input_rejections}')
            elif self.logged_block not in (None, 'WAIT_EDGE_SESSION'):
                self.get_logger().warn(f'Fence 재개: 연속성 세대 {self.fence.continuity} (이전 arm·목표는 세대 결속으로 무효)')
            self.logged_block = self.fence.block



def _shutdown_race(exc):
    """[V3c 2026-11-30] 종료 신호가 컨텍스트를 먼저 닫은 뒤 spin·타이머가 내는 RCLError만 정상 종료로 본다(컨텍스트가 살아 있으면 결함)."""
    return isinstance(exc, RCLError) and not rclpy.ok()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', required=True)
    parser.add_argument('--scan-core', required=True, type=Path)
    parser.add_argument('--ekf', action='store_true', help='[EKF 후보] /odom_nav2·TF를 EKF 출력에서 낸다')
    args, ros_args = parser.parse_known_args()
    cfg = yaml.safe_load((ROOT / 'central_remaps.yaml').read_text())
    rclpy.init(args=ros_args)
    node = Ingress(cfg, args.mode, normalizer(args.scan_core), ekf=args.ekf)
    code = 0
    try:
        # [D3-R-01 수정] rclpy.spin(node) 대신 짧은 spin_once 루프를 쓴다.
        # 종료 순서: (1) 콜백이 stop_reason만 기록 → (2) spin_once가 콜백을 끝내고 반환 → (3) 루프 탈출
        # → (4) 노드(발행자·구독자·타이머) 정리 → (5) 컨텍스트 shutdown(DDS 스레드 정리) → (6) 프로세스 종료.
        # 컨텍스트 종료는 반드시 콜백 *밖*에서 하므로 executor 자기 대기 교착이 없다. 강제 종료(kill)는 쓰지 않는다.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                  # 정상 종료 경로(launch SIGINT·컨텍스트 종료). 종료 단계 예외로 남기지 않는다
    except RCLError as exc:                   # [V3c] 컨텍스트가 닫힌 뒤의 대기 집합 오류(k9a-normal)만 정상 종료
        if not _shutdown_race(exc):
            raise
    finally:
        # 터미널 Ctrl-C는 프로세스 그룹 전체에 SIGINT를 보내고 launch도 자식에게 다시 전달하므로 SIGINT가 2회 올 수 있다.
        # 정리 도중의 두 번째 SIGINT가 KeyboardInterrupt로 정리를 끊지 않도록, 정리 구간에서만 무시한다
        # (정리는 짧고 제한적이며, 멈추는 경우를 가리려는 목적이 아니다 — 멈춤은 종료 시간 측정으로 따로 검증한다).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
