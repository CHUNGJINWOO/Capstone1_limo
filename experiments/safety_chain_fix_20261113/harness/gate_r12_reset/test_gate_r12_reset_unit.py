"""In-process unit tests of the r12 Gate-side reset decision (test-only, isolated domain). Only the ROS graph query is faked."""
import importlib.util, os, time, types, unittest
from pathlib import Path
os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '223'))
assert os.environ['ROS_DOMAIN_ID'] not in ('0', '77')
import rclpy
from geometry_msgs.msg import Twist
SRC = Path(os.environ.get('GATE_SRC') or Path(__file__).resolve().parents[2] / 'candidate_gate_r12/nodes/stall_detector_node.py')   # GATE_SRC: e.g. a proposal-06 patched copy
spec = importlib.util.spec_from_file_location('gate_r12', SRC); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
WD = 'fleet_motion_watchdog'


def info(b, name=WD):
    return types.SimpleNamespace(endpoint_gid=([b] * 4 + [0] * 20) if b is not None else [0] * 24, node_name=name, node_namespace='/')


class Resp:
    success = None; message = ''


class R12Reset(unittest.TestCase):
    ARGS = ['--ros-args', '-p', f'input_exclusive_publishers:=[{WD}]', '-p', 'input_settle_sec:=0.1', '-p', 'reset_quiet_sec:=0.3',
            '-p', 'reset_requires_preconditions:=true']

    @classmethod
    def setUpClass(cls): rclpy.init(args=cls.ARGS)

    @classmethod
    def tearDownClass(cls): rclpy.shutdown()

    def setUp(self):
        self.n = G.StallDetectorNode(); self.graph = [info(1)]
        def fake(topic):
            if isinstance(self.graph, Exception): raise self.graph
            return list(self.graph)
        self.n.get_publishers_info_by_topic = fake
        self.n.health_now = {'chain': [], 'sensor': []}
        self.n.state = G.STATE_FAILSAFE_SENSOR_TIMEOUT
        self.n.raw_rx_t = time.monotonic() + 3600       # writer is sending (tests that need silence set it explicitly)

    def tearDown(self): self.n.destroy_node()

    def reset(self):
        r = self.n.cb_reset_latch(None, Resp()); return r.success, r.message

    def test_clean_failsafe_is_accepted_and_rearms_through_initializing(self):
        ok, msg = self.reset(); self.assertTrue(ok, msg); self.assertEqual(self.n.state, G.STATE_INITIALIZING)
        self.assertEqual(self.n.last_reset['result'], 'ACCEPTED')

    def test_initializing_refused(self):
        self.n.state = G.STATE_INITIALIZING; ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('GATE_INITIALIZING', msg)

    def test_normal_nothing_to_reset(self):
        self.n.state = G.STATE_NORMAL; self.n.fault_latched = False; self.n.in_sticky = None
        ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('NOTHING_TO_RESET', msg)

    def test_sticky_input_latch_counts_as_something_to_reset(self):
        self.n.state = G.STATE_NORMAL; self.n.in_sticky = 'NOT_EXCLUSIVE'; ok, msg = self.reset(); self.assertTrue(ok, msg)

    def test_two_writers_ghost_refused(self):
        self.graph = [info(1), info(2)]; ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('INPUT_WRITERS:2', msg)
        self.assertEqual(self.n.state, G.STATE_FAILSAFE_SENSOR_TIMEOUT); self.assertEqual(self.n.reset_refusals, 1)

    def test_unknown_origin_refused(self):
        for graph, why in (([info(None)], 'INPUT_GID_UNKNOWN'), ([info(3, 'teleop')], 'INPUT_WRITER_NOT_ALLOWED'), ([], 'INPUT_NO_WRITER'),
                           (RuntimeError('rmw'), 'INPUT_LOOKUP_ERROR')):
            self.graph = graph; ok, msg = self.reset(); self.assertFalse(ok, why); self.assertIn(why, msg)

    def test_motion_commanded_refused_then_quiet_accepted(self):
        m = Twist(); m.linear.x = .08; self.n.cb_cmd_raw(m)
        ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('MOTION_COMMANDED', msg)
        time.sleep(.35); self.n.cb_cmd_raw(Twist())          # the live writer keeps sending zeros
        ok, msg = self.reset(); self.assertTrue(ok, msg)

    def test_nonzero_output_refused(self):
        self.n.out_nonzero_t = time.monotonic(); ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('OUTPUT_NOT_ZERO', msg)

    def test_persisting_fault_refused(self):
        self.n.health_now = {'chain': ['tf:map<-odom:LookupException'], 'sensor': ['scan']}
        ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('SENSOR_FAULT:scan', msg); self.assertIn('FAULT_PERSISTS', msg)

    def test_peer_participant_check(self):
        self.n.reset_peer = '/fleet/motion_watchdog/status'
        peer = {'v': [info(1)]}                             # same 4-byte pattern -> same first 12 bytes
        base = self.n.get_publishers_info_by_topic
        self.n.get_publishers_info_by_topic = lambda t: list(peer['v']) if t == self.n.reset_peer else base(t)
        ok, msg = self.reset(); self.assertTrue(ok, msg)
        self.n.state = G.STATE_FAILSAFE_SENSOR_TIMEOUT
        peer['v'] = [info(9)]; ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('INPUT_WRITER_NOT_PEER_PARTICIPANT', msg)
        peer['v'] = []; ok, msg = self.reset(); self.assertIn('INPUT_PEER_WRITERS:0', msg)

    def test_silent_writer_refused(self):
        self.n.raw_rx_t = time.monotonic() - 1.0; ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('INPUT_SILENT', msg)
        self.n.raw_rx_t = None; ok, msg = self.reset(); self.assertIn('INPUT_SILENT', msg)

    def test_health_not_yet_evaluated_refused(self):
        self.n.health_now = None; ok, msg = self.reset(); self.assertFalse(ok); self.assertIn('HEALTH_NOT_EVALUATED', msg)

    def test_readiness_is_published_shape(self):
        rr = self.n.reset_readiness(); self.assertEqual(set(rr), {'enforced', 'ready', 'blockers'}); self.assertTrue(rr['ready'])


class R12ResetDisabled(unittest.TestCase):
    def test_disabled_is_r11_behaviour(self):
        rclpy.init(args=['--ros-args', '-p', 'reset_requires_preconditions:=false'])
        n = G.StallDetectorNode()
        try:
            n.state = G.STATE_NORMAL; r = n.cb_reset_latch(None, Resp()); self.assertTrue(r.success)
            self.assertEqual(n.reset_readiness(), {'enforced': False, 'ready': None, 'blockers': []})
        finally: n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    unittest.main(verbosity=2)
