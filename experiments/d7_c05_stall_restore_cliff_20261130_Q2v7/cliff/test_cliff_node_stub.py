"""cliff_profile_node의 오프라인 시험: rclpy Node·TF를 대역으로 바꿔 생성자·콜백·계약 발행 조건을 실행한다(DDS·ROS 그래프 없음).

실제 QoS·TF·타이머 동작은 확인하지 않는다. 실행(ROS source 뒤 — 메시지 형 import): python3 -s -B test_cliff_node_stub.py
"""
import json
import sys
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rclpy.node                                                     # noqa: E402
from sensor_msgs.msg import CameraInfo, Image                         # noqa: E402

import cliff_profile as cp                                            # noqa: E402
from synth_depth import render                                        # noqa: E402
from test_cliff_profile import FLOOR, camera, floor                   # noqa: E402

RESERVED = sorted(n for n, v in vars(rclpy.node.Node).items() if isinstance(v, property))


class Pub:
    def __init__(self, topic):
        self.topic, self.sent = topic, []

    def publish(self, m):
        self.sent.append(m)


class StubNode:
    overrides = {}

    def __init__(self, name, **kw):
        self._n, self._p, self._pubs, self._subs, self._timers = name, {'use_sim_time': StubNode.overrides.get('use_sim_time', False)}, {}, {}, []

    def declare_parameter(self, k, v):
        self._p[k] = StubNode.overrides.get(k, v)

    def has_parameter(self, k):
        return k in self._p

    def get_parameter(self, k):
        return type('P', (), {'value': self._p[k]})()

    def get_name(self):
        return StubNode.overrides.get('node_name', self._n)

    def create_publisher(self, kind, topic, qos):
        self._pubs[topic] = Pub(topic)
        return self._pubs[topic]

    def create_subscription(self, kind, topic, cb, qos):
        self._subs[topic] = cb

    def create_timer(self, period, cb, clock=None):
        self._timers.append(cb)


for _n in RESERVED:
    setattr(StubNode, _n, property(lambda self: None))


class FakeTf:
    fail = False

    def lookup_transform(self, base, frame, stamp, timeout=None):
        import tf2_ros
        if FakeTf.fail:
            raise tf2_ros.TransformException('no tf')
        r = type('R', (), {})()
        r.transform = type('T', (), {})()
        r.transform.rotation = type('Q', (), {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0})()      # body 규약, 수평
        r.transform.translation = type('V', (), {'x': 0.12, 'y': 0.0, 'z': 0.13})()
        return r


def load(**overrides):
    sys.modules.pop('cliff_profile_node', None)
    StubNode.overrides = overrides
    FakeTf.fail = False
    with mock.patch.object(rclpy.node, 'Node', StubNode):
        import cliff_profile_node as mod
    mod.Buffer = FakeTf
    mod.TransformListener = lambda *a: None
    return mod, mod.CliffProfileNode()


def image(depth, stamp, encoding='32FC1'):
    m = Image()
    m.header.stamp.sec, m.header.frame_id = int(stamp), 'depth_camera_link'
    m.header.stamp.nanosec = int((stamp % 1) * 1e9)
    m.height, m.width, m.encoding = depth.shape[0], depth.shape[1], encoding
    if encoding == '32FC1':
        data = depth.astype('<f4')
        m.step = m.width * 4
    else:
        data = np.where(np.isfinite(depth), depth * 1000, 0).astype('<u2')
        m.step = m.width * 2
    m.data = data.tobytes()
    return m


SIM = dict(use_sim_time=True, frame_convention='body', floor_z=FLOOR, assumed_hfov_rad=1.15)
SHAPE = (240, 320)


def obs(node):
    return json.loads(node._pubs['~/observation'].sent[-1].data)


class NodeTest(unittest.TestCase):
    def test_sim_floor_and_drop(self):
        mod, node = load(**SIM)
        node.on_depth(image(render(camera(), SHAPE, [floor()]), 1.0))
        self.assertEqual(obs(node)['state'], 'GROUND_OBSERVED', obs(node))
        self.assertEqual(len(node._pubs['~/hazard_points'].sent), 0)
        node.on_depth(image(render(camera(), SHAPE, [floor(x1=0.65), floor(x0=0.65, top=FLOOR - 0.2)]), 1.1, '16UC1'))
        self.assertEqual(obs(node)['state'], 'CLIFF_CANDIDATE', obs(node))
        cloud = node._pubs['~/hazard_points'].sent[-1]
        self.assertEqual(cloud.header.frame_id, 'base_footprint')
        xyz = np.frombuffer(bytes(cloud.data), dtype='<f4').reshape(-1, 3)
        self.assertTrue((xyz[:, 0] < 0.8).all() and cloud.width == len(xyz))

    def test_unknown_cases(self):
        mod, node = load(**SIM)
        good = render(camera(), SHAPE, [floor()])
        node.on_depth(image(good, 2.0))
        for stamp, reason in ((2.0, 'STAMP_NOT_ADVANCING'), (1.5, 'STAMP_NOT_ADVANCING')):
            node.on_depth(image(good, stamp))
            self.assertEqual((obs(node)['state'], obs(node)['classification']), ('UNKNOWN', reason))
        FakeTf.fail = True
        node.on_depth(image(good, 3.0))
        self.assertEqual(obs(node)['classification'], 'TF_UNAVAILABLE')
        self.assertEqual((obs(node)['image_stamp'], obs(node)['source_stamp']), (3.0, None))
        FakeTf.fail = False
        bad = image(good, 4.0)
        bad.data = bad.data[:100]
        node.on_depth(bad)
        self.assertTrue(obs(node)['classification'].startswith('INVALID_INPUT'))
        node.last_good_mono = None
        node.heartbeat()
        self.assertEqual((obs(node)['state'], obs(node)['classification'], obs(node)['source_stamp']),
                         ('UNKNOWN', 'NO_FRESH_DEPTH', None))

    def test_requires_calibration_outside_sim(self):
        mod, node = load(frame_convention='body', floor_z=FLOOR)
        node.on_depth(image(render(camera(), SHAPE, [floor()]), 1.0))
        self.assertEqual(obs(node)['classification'], 'NO_CALIBRATION')
        info = CameraInfo()
        info.width, info.height = 320, 240
        info.k = [camera().fx, 0.0, 160.0, 0.0, camera().fy, 120.0, 0.0, 0.0, 1.0]
        node.on_info(info)
        node.on_depth(image(render(camera(), SHAPE, [floor()]), 2.0))
        self.assertEqual(obs(node)['state'], 'GROUND_OBSERVED')
        with self.assertRaises(ValueError):
            load(assumed_hfov_rad=1.15)

    def test_gate_contract_only_in_sim_with_expected_name(self):
        mod, node = load(**SIM)
        self.assertNotIn(mod.SIM_GATE_TOPIC, node._pubs)
        for bad in (dict(publish_sim_gate_contract=True), dict(SIM, publish_sim_gate_contract=True, node_name='other')):
            with self.assertRaises(ValueError):
                load(**bad)
        mod, node = load(**dict(SIM, publish_sim_gate_contract=True))
        node.on_depth(image(render(camera(), SHAPE, [floor(x1=0.65), floor(x0=0.65, top=FLOOR - 0.2)]), 5.0))
        msg = json.loads(node._pubs[mod.SIM_GATE_TOPIC].sent[-1].data)
        self.assertEqual((msg['contract'], msg['state'], msg['source_stamp']), ('cliff-observation/0-sim', 'CLIFF_CANDIDATE', 5.0))
        node.last_good_mono = None
        node.heartbeat()
        msg = json.loads(node._pubs[mod.SIM_GATE_TOPIC].sent[-1].data)
        self.assertEqual(msg['state'], 'UNKNOWN')
        self.assertNotIn('source_stamp', msg)

    def test_no_velocity_surface(self):
        source = (Path(__file__).resolve().parent / 'cliff_profile_node.py').read_text()
        for word in ('Twist', 'create_client', 'ActionClient', 'reset_latch'):
            self.assertNotIn(word, source)


if __name__ == '__main__':
    unittest.main(verbosity=2)
