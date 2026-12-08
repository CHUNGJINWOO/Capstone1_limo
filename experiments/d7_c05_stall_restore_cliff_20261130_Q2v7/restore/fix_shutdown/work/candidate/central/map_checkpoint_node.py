"""지도 체크포인트 A안 — Central 노드(읽기 구독 2개 + 기존 저장 서비스 호출). 속도·승인·임무 경로에 발행자가 없다.

구독: /map(OccupancyGrid, transient local), /d5/gate/status(String JSON, transient local),
      /slam_toolbox/graph_visualization(MarkerArray, 원본 바이트로 받아 저장할 때만 해석) — 복구 검증의 pose graph 비교 기준
호출: /slam_toolbox/serialize_map(기존 RosSaver가 만든 client), map_saver_cli(기존 RosSaver.save_raster의 자식 프로세스)
발행: 없음. 결과는 <checkpoint_dir>/STATUS.json 과 각 체크포인트의 manifest.json·status.json 파일로만 남긴다.

저장은 별도 스레드에서 하고 ROS 콜백은 계속 돈다(비동기). 저장 중 들어온 시점은 건너뛴다(중복 방지, Scheduler).
launch에서 감시 가드(OnProcessExit → 그래프 종료)에 넣지 않는다: 이 노드가 죽어도 맵핑·주행 판정은 바뀌지 않아야 한다.

매개변수
  checkpoint_dir  (필수) 저장 위치. 그래프가 죽어도 남아야 하므로 tmpfs(/dev/shm)가 아닌 디스크.
  period_s        (30)   맵핑 RUNNING 중 저장 주기 [s], 5 이상
  min_free_mb     (500)  이보다 디스크 여유가 작으면 저장하지 않음
  raster_warmup_s (0)    map_saver_cli 전 보조 참가자 대기 [s]. 실차 Agent에서 쓰던 우회(원인 미확정)이며 Central에서는 기본 끔
  agent_package_dir      기존 저장 워커가 든 limo_robot_agent 패키지 폴더(기본: 이 후보의 fleet_control/agent/limo_robot_agent)
"""
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy._rclpy_pybind11 import RCLError
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import map_checkpoint_core as core                                  # noqa: E402

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DEFAULT_AGENT_DIR = HERE.parent / 'fleet_control' / 'agent' / 'limo_robot_agent'


def load_agent_saver(agent_dir: Path):
    """기존 저장 워커 모듈을 불러온다. map_saver_cli를 띄우는 spawn_owned는 '-m limo_robot_agent.local_process'로 자식을 만들기
    때문에, 자식 파이썬도 같은 패키지를 찾도록 PYTHONPATH 앞에 넣는다."""
    agent_dir = Path(agent_dir).resolve()
    if not (agent_dir / 'limo_robot_agent' / 'map_save_worker.py').is_file():
        raise FileNotFoundError('limo_robot_agent.map_save_worker not found under %s' % agent_dir)
    sys.path.insert(0, str(agent_dir))
    os.environ['PYTHONPATH'] = os.pathsep.join([str(agent_dir)] + ([os.environ['PYTHONPATH']] if os.environ.get('PYTHONPATH') else []))
    from limo_robot_agent import local_process, map_save_worker
    return map_save_worker, local_process


def context_from_gate(status: dict):
    """게이트 상태 JSON → 체크포인트에 필요한 세션·맵핑 정보. 실시간 SLAM 지도(live)가 아니면 None(저장 지도 모드는 대상 아님)."""
    if not isinstance(status, dict):
        return None
    m = status.get('map') or {}
    session = status.get('central_session')
    if not session or m.get('live') is not True:
        return None
    return {'central_session': session, 'mapping': status.get('mapping'), 'map_id': m.get('map_id'),
            'map_version': m.get('map_version'), 'content_hash': m.get('content_hash'),
            'edge_boot_id': (status.get('edge') or {}).get('boot_id'),
            'pose': (status.get('localization') or {}).get('pose') if (status.get('localization') or {}).get('ok') else None}


def grid_from_msg(msg) -> core.Grid:
    q = msg.info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    p = msg.info.origin.position
    return core.Grid(int(msg.info.width), int(msg.info.height), float(msg.info.resolution), (float(p.x), float(p.y), float(yaw)),
                     msg.header.frame_id, msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
                     np.asarray(msg.data, dtype=np.int8).tobytes(), time.monotonic())


class RobotAdapter:
    """기존 RosSaver가 기대하는 robot 객체의 최소 구현: create_client, map_meta, map_version, lock, snapshot()."""

    def __init__(self, node: Node):
        self.node = node
        self.lock = threading.Lock()
        self.map_meta = None
        self.map_version = None
        self.pose = None

    def create_client(self, srv_type, name):
        return self.node.create_client(srv_type, name)

    def snapshot(self):
        with self.lock:
            p = self.pose
        if not p:
            return {'pose': {'status': 'UNKNOWN'}}
        return {'pose': {'status': 'OK', 'x': p[0], 'y': p[1], 'yaw_rad': p[2]}}


class MapCheckpointNode(Node):
    def __init__(self):
        super().__init__('d5_map_checkpoint')
        for name, default in (('checkpoint_dir', ''), ('period_s', 30.0), ('min_free_mb', 500), ('raster_warmup_s', 0.0),
                              ('agent_package_dir', str(DEFAULT_AGENT_DIR))):
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value
        root = g('checkpoint_dir')
        if not root or not os.path.isabs(root):
            raise ValueError('checkpoint_dir(절대 경로)가 필요합니다')
        if os.path.realpath(root).startswith('/dev/shm'):
            raise ValueError('checkpoint_dir은 /dev/shm(종료 때 사라지는 메모리) 아래에 둘 수 없습니다')
        saver_module, local_process = load_agent_saver(g('agent_package_dir'))
        saver_module.WARMUP_S = float(g('raster_warmup_s'))
        self.robot = RobotAdapter(self)
        # 서비스 client는 spin 전에 만든다(실차에서 spin 뒤 생성 시 구독이 멈춘 기록: 기존 agent_node 주석).
        self.saver = saver_module.RosSaver(self.robot, free_thresh=core.FREE_THRESH)
        self.store = core.CheckpointStore(Path(root), local_process.write_json)
        for path in self.store.recover():
            self.get_logger().warn('이전 저장이 중단된 폴더를 INTERRUPTED로 표시: %s' % path)
        self.history = core.GridHistory()
        # [fix1] 속성 이름 gate_context: rclpy Node에는 읽기 전용 속성 'context'(DDS 컨텍스트)가 있어 self.context에 값을 넣으면
        # AttributeError로 노드가 시작하지 못한다(격리 시험 isoA-175758에서 확인).
        self.gate_context = None
        self.scheduler = core.Scheduler(float(g('period_s')))
        # [restore1] 그래프 상태 기준과 위치추정 단서. 둘 다 읽기만 하며 저장·안전 판정을 바꾸지 않는다.
        self.graph = core.GraphObserver(lambda raw: core.graph_snapshot(deserialize_message(raw, MarkerArray).markers))
        self.evidence = core.LocalizationEvidence()
        self.checkpointer = core.Checkpointer(self.store, self.saver, self.history, lambda: self.gate_context, self.scheduler,
                                              int(g('min_free_mb')) * 1024 * 1024,
                                              ros_now_ns=lambda: self.get_clock().now().nanoseconds,
                                              log=lambda s: self.get_logger().info(s),
                                              graph=self.graph, evidence=self.evidence)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, TL)
        self.create_subscription(String, '/d5/gate/status', self.on_gate, TL)
        self.create_subscription(MarkerArray, core.GRAPH_TOPIC, self.graph.add, 1, raw=True)
        # 단조 시계 1 Hz: sim 시계가 멈춰도 판정이 멈추지 않는다(저장은 속도·안전 판정과 무관).
        self.create_timer(1.0, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('map checkpoint ready dir=%s period=%.0fs' % (root, self.scheduler.period))

    def on_map(self, msg):
        grid = grid_from_msg(msg)
        self.history.add(grid)
        known = int((np.frombuffer(grid.data, dtype=np.int8) >= 0).sum())
        with self.robot.lock:
            self.robot.map_meta = {'known_cells': known}
            self.robot.map_version = grid.digest[:16]

    def on_gate(self, msg):
        try:
            status = json.loads(msg.data)
            ctx = context_from_gate(status)
        except ValueError:
            return
        self.gate_context = ctx
        with self.robot.lock:
            self.robot.pose = ctx.get('pose') if ctx else None
        if ctx:
            self.evidence.observe(ctx['central_session'], core.localization_hints(status), time.time())
            self.scheduler.observe(ctx['central_session'], ctx['mapping'])

    def tick(self):
        grid = self.history.latest()
        reason = self.scheduler.due(time.monotonic(), grid.digest if grid else None, self.checkpointer.busy)
        if reason:
            self.checkpointer.request(reason)


def _shutdown_race(exc):
    """[2026-11-30] 종료 신호가 컨텍스트를 먼저 닫은 뒤 spin·타이머가 내는 RCLError만 정상 종료로 본다(게이트 노드와 같은 기준).
    컨텍스트가 살아 있는데 난 RCLError는 결함이므로 그대로 올린다."""
    return isinstance(exc, RCLError) and not rclpy.ok()


def main():
    rclpy.init()
    node = MapCheckpointNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError as exc:                   # m5(11-30): SIGINT 뒤 'failed to initialize wait set'으로 rc=1
        if not _shutdown_race(exc):
            raise
    finally:
        node.checkpointer.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
