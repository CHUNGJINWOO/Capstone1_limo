"""복구 검증 노드 — 격리된 ROS 그래프에서 검증용 slam_toolbox 1개를 띄워 **해시를 확인한 사본**만 읽힌다.

데이터 흐름: VerifiedCopy → (직전 해시 재확인) → /d5_restore/slam_toolbox/deserialize_map → /d5_restore/map·graph_visualization 관측
            → Observation → map_restore_core.judge()
발행: 없음. 호출: 위 deserialize_map 서비스 하나. 속도·승인·임무·게이트·Agent 토픽을 구독하지도 발행하지도 않는다.
이 모듈은 격리 확인(map_restore_tool.py)을 통과한 뒤에만 불러온다. 실제 ROS 그래프에서의 동작은 **런타임 미검증**이다.
"""
import os
import resource
import subprocess
import sys
import time
from pathlib import Path

import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_toolbox.srv import DeserializePoseGraph
from visualization_msgs.msg import MarkerArray

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import map_checkpoint_core as core                                   # noqa: E402
import map_restore_core as restore                                   # noqa: E402
from map_checkpoint_node import grid_from_msg                        # noqa: E402  (/map → Grid 변환 재사용)

NODE_NAME = 'd5_restore_verify'
TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DEFAULT_TIMEOUTS = {'discovery': 2.0, 'service': 30.0, 'call': 60.0, 'map': 20.0, 'settle': 3.0}   # [s] 후보 값


class RestoreVerifyNode(Node):
    def __init__(self):
        super().__init__(NODE_NAME, namespace=restore.RESTORE_NAMESPACE, enable_rosout=False, start_parameter_services=False)
        self.map_msg = None
        self.graph_msg = None
        self.deserialize = self.create_client(DeserializePoseGraph, 'slam_toolbox/deserialize_map')
        self.create_subscription(OccupancyGrid, 'map', self.on_map, TL)
        self.create_subscription(MarkerArray, 'slam_toolbox/graph_visualization', self.on_graph, 1)

    def on_map(self, msg):
        self.map_msg = msg

    def on_graph(self, msg):
        self.graph_msg = msg

    def forget(self):
        """역직렬화 요청 직전에 호출: 요청 전의 메시지를 결과로 착각하지 않는다."""
        self.map_msg = None
        self.graph_msg = None


class IsolatedSlamLoader:
    """run_graph_restore()에 넘기는 loader. spin_once(node, timeout)를 주입받아 단일 스레드로 관측한다."""

    def __init__(self, node, spin_once, local_process, slam_binary: str, operational_params: Path, run_dir: Path, timeouts=None):
        self.node, self.spin_once, self.local_process = node, spin_once, local_process
        self.binary, self.params_src, self.run_dir = str(slam_binary), Path(operational_params), Path(run_dir)
        self.t = dict(DEFAULT_TIMEOUTS, **(timeouts or {}))

    def spin_until(self, condition, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while True:
            if condition():
                return True
            if time.monotonic() >= deadline:
                return False
            self.spin_once(self.node, 0.05)

    def spin_for(self, seconds: float) -> None:
        self.spin_until(lambda: False, seconds)

    def __call__(self, copy: restore.VerifiedCopy) -> restore.Observation:
        if not isinstance(copy, restore.VerifiedCopy):
            raise restore.RestoreError('VERIFICATION_REQUIRED', 'loader는 VerifiedCopy만 받는다')
        node = self.node
        self.spin_for(self.t['discovery'])
        problems = restore.foreign_graph_problems(node.get_node_names_and_namespaces(), node.deserialize.service_is_ready(),
                                                  node.get_name(), node.get_namespace())
        if problems:                                             # 다른 노드가 보이면 격리가 아니다 → SLAM을 띄우지 않는다
            raise restore.RestoreError('FOREIGN_ROS_GRAPH', '; '.join(problems))
        self.run_dir.mkdir(parents=True, exist_ok=True)
        params = self.run_dir / 'restore_slam_params.yaml'
        params.write_text(yaml.safe_dump(restore.restore_slam_params(yaml.safe_load(self.params_src.read_text())), sort_keys=False))
        log_path = self.run_dir / 'restore_slam.log'
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))         # 손상 파일로 중단해도 core dump가 디스크를 채우지 않게
        obs = restore.Observation()
        with open(log_path, 'ab') as log:
            proc = self.local_process.spawn_owned(restore.restore_slam_command(self.binary, str(params)), stdout=log,
                                                  stderr=subprocess.STDOUT,
                                                  env=dict(os.environ, RCUTILS_LOGGING_BUFFERED_STREAM='0'))
            try:
                self.spin_until(lambda: node.deserialize.service_is_ready() or proc.poll() is not None, self.t['service'])
                if proc.poll() is None and node.deserialize.service_is_ready():
                    self.spin_for(1.0)
                    publishers = node.count_publishers(restore.NO_SCAN_TOPIC)
                    node.forget()
                    request = DeserializePoseGraph.Request()
                    request.filename = copy.graph_prefix
                    request.match_type = DeserializePoseGraph.Request.START_AT_FIRST_NODE
                    copy.reverify()                              # 요청 직전 해시 재확인
                    started = time.monotonic()
                    future = node.deserialize.call_async(request)
                    self.spin_until(lambda: future.done() or proc.poll() is not None, self.t['call'])
                    obs.service_returned = future.done() and future.exception() is None
                    if self.spin_until(lambda: node.map_msg is not None or proc.poll() is not None, self.t['map']) \
                            and node.map_msg is not None:
                        obs.seconds_to_map = round(time.monotonic() - started, 3)
                    self.spin_for(self.t['settle'])              # 뒤늦은 중단·오류와 최신 지도·그래프를 기다린다
                    obs.input_publishers = max(publishers, node.count_publishers(restore.NO_SCAN_TOPIC))
                    if node.map_msg is not None:
                        obs.grid = grid_from_msg(node.map_msg)
                    if node.graph_msg is not None:
                        obs.graph = core.graph_snapshot(node.graph_msg.markers)
                obs.returncode = proc.poll()                     # 정지 명령 **전에** 기록(정상 종료를 중단으로 세지 않게)
                obs.log_lines = log_path.read_text(errors='replace').splitlines()
            finally:
                self.local_process.stop_owned(proc)
        return obs
