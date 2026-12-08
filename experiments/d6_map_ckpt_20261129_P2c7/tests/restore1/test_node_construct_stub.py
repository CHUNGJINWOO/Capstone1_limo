"""노드 생성자의 **오프라인** 시험: rclpy.node.Node를 대역으로 바꿔 두 노드의 __init__과 loader 흐름을 실행한다(DDS·ROS 그래프 없음).

왜: fix1 이전 후보는 self.context에 값을 넣어 시작하지 못했는데, 노드를 만들지 않는 단위 시험 41건이 놓쳤다.
대역 Node는 실제 Node 클래스의 **읽기 전용 속성 이름**을 그대로 읽기 전용으로 만들어 같은 종류의 충돌을 잡는다.
한계: 실제 노드 생성이 아니다. QoS·서비스·타이머·매개변수의 실제 동작은 tests/restore1/ros_runtime(필수 회귀, 실행 승인 필요)에서 확인한다.
실행: python3 -s -B test_node_construct_stub.py [후보 폴더]   (ROS source 뒤: 메시지 형과 Node 속성 이름을 읽기 위해 import만 한다)
"""
import json
import sys
import time
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
CAND = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else None
import test_map_checkpoint as fx                                     # noqa: E402

CAND = CAND or fx.CAND
sys.path.insert(0, str(CAND / 'central'))

import rclpy.node                                                    # noqa: E402

RESERVED = sorted(n for n, v in vars(rclpy.node.Node).items() if isinstance(v, property))


class StubParam:
    def __init__(self, value):
        self.value = value


class StubClient:
    def __init__(self, name):
        self.name, self.ready = name, False

    def service_is_ready(self):
        return self.ready


class StubNode:
    overrides = {}

    def __init__(self, name, namespace='', **kwargs):
        self._stub = {'name': name, 'namespace': namespace or '/', 'kwargs': kwargs, 'params': {}, 'subs': [], 'clients': [],
                      'timers': [], 'logs': [], 'publishers_count': 0, 'nodes': None}

    def declare_parameter(self, name, default):
        self._stub['params'][name] = StubNode.overrides.get(name, default)

    def get_parameter(self, name):
        return StubParam(self._stub['params'][name])

    def create_subscription(self, kind, topic, callback, qos, **kwargs):
        self._stub['subs'].append((topic, callback, kwargs))

    def create_client(self, kind, name):
        c = StubClient(name)
        self._stub['clients'].append(c)
        return c

    def create_timer(self, period, callback, clock=None):
        self._stub['timers'].append((period, callback))

    def get_logger(self):
        logs = self._stub['logs']
        return type('L', (), {'info': lambda s, m: logs.append(m), 'warn': lambda s, m: logs.append(m)})()

    def get_name(self):
        return self._stub['name']

    def get_namespace(self):
        return self._stub['namespace']

    def get_node_names_and_namespaces(self):
        return self._stub['nodes'] or [(self.get_name(), self.get_namespace())]

    def count_publishers(self, topic):
        return self._stub['publishers_count']


for _name in RESERVED:                                               # 실제 Node의 읽기 전용 속성 → 대역에서도 읽기 전용
    setattr(StubNode, _name, property(lambda self: None))


def load(module):
    for name in ('map_checkpoint_node', 'map_restore_node'):
        sys.modules.pop(name, None)
    with mock.patch.object(rclpy.node, 'Node', StubNode):
        return __import__(module)


class CheckpointNodeConstructTest(unittest.TestCase):
    def test_constructs_and_wires(self):
        self.assertIn('context', RESERVED)
        mod = load('map_checkpoint_node')
        root = fx.tmpdir('ckpt_node_')
        StubNode.overrides = {'checkpoint_dir': str(root), 'agent_package_dir': str(CAND / 'fleet_control/agent/limo_robot_agent')}
        node = mod.MapCheckpointNode()
        topics = sorted(t for t, _, _ in node._stub['subs'])
        expected = ['/d5/gate/status', '/map']
        if hasattr(mod.core, 'GRAPH_TOPIC'):
            expected.append(mod.core.GRAPH_TOPIC)
        self.assertEqual(topics, sorted(expected))
        self.assertEqual([c.name for c in node._stub['clients']], ['/slam_toolbox/serialize_map'])
        self.assertEqual(len(node._stub['timers']), 1)
        status = {'central_session': 's1', 'mapping': 'RUNNING', 'map': {'live': True, 'map_id': 'm'},
                  'last_invalidation': 'EDGE_SAFETY_BLOCKED:STALL_LATCHED', 'localization': {'ok': True, 'pose': [0, 0, 0]}}
        node.on_gate(type('M', (), {'data': json.dumps(status)})())
        self.assertEqual(node.gate_context['central_session'], 's1')
        if hasattr(node, 'evidence'):
            self.assertEqual(node.evidence.snapshot('s1')['assessment'], 'SUSPECT_AUTOMATIC_HINT')
        node.tick()

    def test_rejects_bad_directory(self):
        mod = load('map_checkpoint_node')
        for bad in ('', 'relative', '/dev/shm/x'):
            StubNode.overrides = {'checkpoint_dir': bad}
            with self.assertRaises(ValueError):
                mod.MapCheckpointNode()


class RestoreNodeConstructTest(unittest.TestCase):
    def setUp(self):
        if not (CAND / 'central/map_restore_node.py').is_file():
            self.skipTest('이 후보에는 복구 노드가 없다')
        self.mod = load('map_restore_node')

    def test_constructs(self):
        node = self.mod.RestoreVerifyNode()
        self.assertEqual((node.get_name(), node.get_namespace()), ('d5_restore_verify', '/d5_restore'))
        self.assertEqual(node._stub['kwargs'], {'enable_rosout': False, 'start_parameter_services': False})
        self.assertEqual([c.name for c in node._stub['clients']], ['slam_toolbox/deserialize_map'])
        node.on_map('m')
        node.on_graph('g')
        node.forget()
        self.assertEqual((node.map_msg, node.graph_msg), (None, None))

    def loader(self, node, spawned):
        class Local:
            def spawn_owned(self, *a, **k):
                spawned.append(a)
                raise RuntimeError('spawn must not happen')

            def stop_owned(self, p):
                pass

        return self.mod.IsolatedSlamLoader(node, lambda n, s: time.sleep(0.001), Local(), '/bin/false', Path('/nonexistent'),
                                           fx.tmpdir('restore_run_'), {'discovery': 0.01})

    def test_loader_rejects_unverified_and_foreign_graph(self):
        restore = self.mod.restore
        spawned = []
        node = self.mod.RestoreVerifyNode()
        with self.assertRaises(restore.RestoreError):
            self.loader(node, spawned)(Path('/tmp/graph'))
        copy = restore.VerifiedCopy(restore._COPY_KEY, fx.tmpdir('copy_'), {})
        node._stub['nodes'] = [('d5_restore_verify', '/d5_restore'), ('slam_toolbox', '/')]
        with self.assertRaises(restore.RestoreError) as ctx:
            self.loader(node, spawned)(copy)
        self.assertEqual(ctx.exception.code, 'FOREIGN_ROS_GRAPH')
        node._stub['nodes'] = None
        node.deserialize.ready = True                              # 띄우기 전인데 서버가 있다 → 남의 SLAM
        with self.assertRaises(restore.RestoreError):
            self.loader(node, spawned)(copy)
        self.assertEqual(spawned, [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
