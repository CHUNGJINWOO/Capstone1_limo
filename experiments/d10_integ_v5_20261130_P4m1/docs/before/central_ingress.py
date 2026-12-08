"""토픽 경계에서 센서, 원본 Edge 추정치, TF를 검증해 Central 소비자에게 전달한다."""
import argparse
from array import array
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
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, LaserScan, PointCloud2, PointField
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from central_core import Fence, normalized, stamp_ns, xyz

ROOT = Path(__file__).resolve().parent
STATIC_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def normalizer(source):
    spec = spec_from_file_location('field_scan_normalizer_core', source)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.normalize


class Ingress(Node):
    def __init__(self, config, mode, scan_core):
        super().__init__('d3_ingress')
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
        # 차단 사유가 확정되면 값이 채워진다. 메인 루프가 이 값을 보고 정상 순서로 종료한다(D3-R-01).
        self.stop_reason = None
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
            self.pub['odom'].publish(msg)
            self.stats['odom_out'] += 1

    def on_tf(self, msg):
        for transform in msg.transforms:
            if (transform.header.frame_id, transform.child_frame_id) != ('odom', 'base_footprint'):
                self.stats['TF_EDGE_REJECTED'] += 1
            elif self.gated('tf', transform.header):
                self.pub['tf'].publish(TFMessage(transforms=[transform]))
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
        if self.last_wall is not None and (time.monotonic() - self.last_wall) * 1000 > self.config['limits_ms']['heartbeat']:
            self.fence.stop('EDGE_HEARTBEAT_LOST')
        now = self.get_clock().now().nanoseconds
        ages = {key: (now - self.fence.last[key]) / 1_000_000 if key in self.fence.last else None
                for key in ('scan', 'odom', 'tf', 'depth')}
        if not getattr(self, 'enable_depth', True):
            ages.pop('depth')
        unavailable = [f'{key.upper()}_MISSING_OR_STALE' for key, age in ages.items()
                       if age is None or age < -20 or age > self.config['limits_ms'][key]]
        if self.fence.identity is not None:
            late = any(ages[k] is not None and ages[k] > self.config['limits_ms'][k] for k in ('scan', 'odom', 'tf'))
            if late:
                self.fence.stop('EDGE_INPUT_STALE')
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
            'motion_allowed': False, 'drive_authority': False,
        })))
        if self.fence.block not in (None, 'WAIT_EDGE_SESSION') and self.stop_reason is None:
            # [D3-R-01 수정] 콜백 안에서 rclpy.try_shutdown()을 호출하면 안 된다.
            # Humble의 rclpy는 컨텍스트 종료 시 on_shutdown 훅(reset_executor)이 executor.shutdown()을 부르고,
            # 이 호출은 "현재 spin 중인 콜백이 끝나기"를 기다린다. 그런데 기다리는 쪽이 바로 그 콜백(이 함수)이라
            # 자기 자신을 기다리는 교착(self-deadlock)에 빠진다. 그래서 여기서는 사유만 기록하고,
            # 실제 종료는 콜백 밖 메인 루프(main)가 spin_once 반환 후 수행한다.
            self.stop_reason = self.fence.block
            self.get_logger().error(f'그래프 종료 필요: {self.fence.block}, 입력 진단: {self.first_input_rejections}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', required=True)
    parser.add_argument('--scan-core', required=True, type=Path)
    args, ros_args = parser.parse_known_args()
    cfg = yaml.safe_load((ROOT / 'central_remaps.yaml').read_text())
    rclpy.init(args=ros_args)
    node = Ingress(cfg, args.mode, normalizer(args.scan_core))
    code = 0
    try:
        # [D3-R-01 수정] rclpy.spin(node) 대신 짧은 spin_once 루프를 쓴다.
        # 종료 순서: (1) 콜백이 stop_reason만 기록 → (2) spin_once가 콜백을 끝내고 반환 → (3) 루프 탈출
        # → (4) 노드(발행자·구독자·타이머) 정리 → (5) 컨텍스트 shutdown(DDS 스레드 정리) → (6) 프로세스 종료.
        # 컨텍스트 종료는 반드시 콜백 *밖*에서 하므로 executor 자기 대기 교착이 없다. 강제 종료(kill)는 쓰지 않는다.
        while rclpy.ok() and node.stop_reason is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.stop_reason is not None:
            code = 3  # 차단으로 인한 종료. launch 의 OnProcessExit 가드가 나머지 그래프를 닫는다.
    except KeyboardInterrupt:
        pass
    finally:
        # 터미널 Ctrl-C는 프로세스 그룹 전체에 SIGINT를 보내고 launch도 자식에게 다시 전달하므로 SIGINT가 2회 올 수 있다.
        # 정리 도중의 두 번째 SIGINT가 KeyboardInterrupt로 정리를 끊지 않도록, 정리 구간에서만 무시한다
        # (정리는 짧고 제한적이며, 멈추는 경우를 가리려는 목적이 아니다 — 멈춤은 종료 시간 측정으로 따로 검증한다).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
