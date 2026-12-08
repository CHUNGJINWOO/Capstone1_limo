"""[점검용] Central 그래프 대신 격리 namespace에서 Agent가 구독하는 토픽을 내는 모의 게이트. 실제 게이트·센서·로봇이 아니다.
arm·disarm·맵핑 요청에 상태만 바꿔 답한다(판정 없음). 이름에 d5_central.launch.py 인자를 받는 것은 agent_attach.sh의 대상 확인용."""
import json
import time
import uuid

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SESSION = 'mockcentral1'


class Gate(Node):
    def __init__(self):
        super().__init__('mock_gate')
        self.armed, self.arm_id, self.mapping = False, None, 'IDLE'
        self.status = self.create_publisher(String, '/d5/gate/status', TL)
        self.central = self.create_publisher(String, '/d3/central/state', TL)
        self.edge = self.create_publisher(String, '/d5/edge/state', 1)
        self.events = self.create_publisher(String, '/d5/gate/events', 50)
        self.map = self.create_publisher(OccupancyGrid, '/map', TL)
        self.create_subscription(String, '/d5/operator/request', self.on_op, 20)
        grid = OccupancyGrid(); grid.header.frame_id = 'map'
        grid.info.resolution, grid.info.width, grid.info.height = 0.05, 20, 20
        grid.data = [0] * 400
        self.map.publish(grid)
        self.create_timer(0.2, self.tick)

    def send(self, pub, data):
        pub.publish(String(data=json.dumps(data)))

    def on_op(self, m):
        d = json.loads(m.data)
        print('mock_gate: op', d.get('op'), d.get('action', ''), 'permit' if d.get('map_permit') else 'no-permit', flush=True)
        if d.get('op') == 'arm':
            self.armed, self.arm_id = True, 'arm_' + uuid.uuid4().hex[:8]
            self.send(self.events, {'type': 'armed', 'arm_id': self.arm_id})
        elif d.get('op') == 'disarm':
            self.armed, self.arm_id = False, None
            self.send(self.events, {'type': 'disarmed', 'code': 'OPERATOR_DISARM'})
        elif d.get('op') == 'mapping':
            self.mapping = {'start': 'RUNNING', 'resume': 'RUNNING', 'pause': 'PAUSED', 'stop': 'STOPPED'}[d.get('action')]
            self.send(self.events, {'type': 'mapping', 'state': self.mapping})
        self.tick()

    def tick(self):
        self.send(self.central, {'edge_session': ['edge-mock', 1], 'edge_boot_id': '7', 'age_ms': {'scan': 50}})
        self.send(self.edge, {'link_connected': True, 'binder': {'edge_heartbeat_age_s': 0.1, 'edge_state': 'STANDBY'}, 'safety': {}})
        self.send(self.status, {'state': 'IDLE', 'armed': self.armed, 'arm_id': self.arm_id, 'mapping': self.mapping, 'block_reasons': [],
                                'drive_authority': False, 'active': None, 'central_session': SESSION, 'map_permit_api': 1, 'map_permit': None,
                                'map': {'map_id': 'slam-' + SESSION[:12], 'map_version': 'live', 'live': True},
                                'localization': {'ok': True, 'reason': 'OK', 'age_s': 0.1, 'pose': [0.3, 0.3, 0.0]},
                                'safety_profile': {'profile': 'mock', 'drive_allowed_by_profile': True, 'required': [], 'evidence': {}}})


def main():
    rclpy.init()
    node = Gate()
    try:
        end = time.monotonic() + 90
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
