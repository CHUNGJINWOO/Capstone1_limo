"""In-process unit tests of the r11 /cmd_vel_raw input-source rule (test-only, isolated domain).
The ROS graph query is replaced by a fake so lookup failures and unreadable GIDs can be forced; everything else is the real node code."""
import importlib.util, math, os, sys, time, types, unittest
from pathlib import Path
os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '223'))
assert os.environ['ROS_DOMAIN_ID'] not in ('0', '77')
import rclpy
from geometry_msgs.msg import Twist
SRC = Path(__file__).resolve().parents[2] / 'candidate_gate_r11/nodes/stall_detector_node.py'
spec = importlib.util.spec_from_file_location('gate_r11', SRC); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
WD = 'fleet_motion_watchdog'


def info(gid_byte, name=WD, ns='/'):
    return types.SimpleNamespace(endpoint_gid=[gid_byte] * 4 + [0] * 20 if gid_byte is not None else [0] * 24, node_name=name, node_namespace=ns)


def tw(vx=.08, wz=0.):
    m = Twist(); m.linear.x, m.angular.z = float(vx), float(wz); return m


class GateInput(unittest.TestCase):
    @classmethod
    def setUpClass(cls): rclpy.init(args=['--ros-args', '-p', f'input_exclusive_publishers:=[{WD}]', '-p', 'input_settle_sec:=0.2',
                                          '-p', 'input_max_abs_linear_x:=0.2', '-p', 'input_max_abs_angular_z:=0.6', '-p', 'input_invalid_hold_sec:=0.3'])

    @classmethod
    def tearDownClass(cls): rclpy.shutdown()

    def setUp(self):
        self.n = G.StallDetectorNode(); self.graph = [info(1)]
        def fake(topic):
            if isinstance(self.graph, Exception): raise self.graph
            return list(self.graph)
        self.n.get_publishers_info_by_topic = fake

    def tearDown(self): self.n.destroy_node()

    def bind(self):
        self.n.input_graph(); time.sleep(.25); self.assertTrue(self.n.input_graph()); self.assertIsNotNone(self.n.in_bound)

    def send(self, m=None):
        self.n.cb_cmd_raw(m or tw()); return self.n.latest_cmd.linear.x

    def faults(self): return self.n.input_faults(0.0)

    def test_normal_single_writer_is_bound_after_settle(self):
        self.assertEqual(self.send(), 0.0)                  # not yet settled: dropped
        self.bind(); self.assertAlmostEqual(self.send(), .08); self.assertEqual(self.faults(), [])

    def test_lookup_failure_is_fault_and_drops(self):
        self.bind(); self.graph = RuntimeError('rmw')
        self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:LOOKUP_ERROR:RuntimeError', self.faults())

    def test_unreadable_gid_is_fault_and_drops(self):
        self.bind(); self.graph = [info(None)]
        self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:GID_UNKNOWN', self.faults())

    def test_same_writer_after_lookup_gap_needs_settle_again(self):
        self.bind(); self.graph = RuntimeError('x'); self.send(); self.graph = [info(1)]
        self.assertEqual(self.send(), 0.0); self.assertEqual(self.faults(), [])     # same GID: not a fault, but not yet usable
        time.sleep(.25); self.assertAlmostEqual(self.send(), .08)

    def test_second_writer_is_sticky_until_reset(self):
        self.bind(); self.graph = [info(1), info(2, 'rogue')]
        self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:NOT_EXCLUSIVE', self.faults())
        self.graph = [info(1)]; time.sleep(.3)
        self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:NOT_EXCLUSIVE', self.faults())   # rogue left: still blocked
        self.n.input_on_reset(); self.bind(); self.assertAlmostEqual(self.send(), .08)

    def test_changed_gid_is_sticky_and_not_transferred(self):
        self.bind(); old = self.n.in_bound; self.graph = [info(3)]               # same name, different writer
        self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:PUBLISHER_CHANGED', self.faults())
        time.sleep(.3); self.assertEqual(self.send(), 0.0); self.assertEqual(self.n.in_bound, old)
        self.n.input_on_reset(); self.bind(); self.assertNotEqual(self.n.in_bound, old); self.assertAlmostEqual(self.send(), .08)

    def test_original_lost_then_other_writer(self):
        self.bind(); self.graph = []
        self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:PUBLISHER_LOST', self.faults())
        self.graph = [info(4)]; self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:PUBLISHER_CHANGED', self.faults())

    def test_unexpected_node_name(self):
        self.graph = [info(5, 'teleop')]; self.assertEqual(self.send(), 0.0); time.sleep(.25)
        self.assertEqual(self.send(), 0.0); self.assertIn('cmd_input:UNEXPECTED_PUBLISHER', self.faults()); self.assertIsNone(self.n.in_bound)

    def test_unresolved_name_never_binds(self):
        self.graph = [info(6, '_NODE_NAME_UNKNOWN_')]; self.send(); time.sleep(.25)
        self.assertEqual(self.send(), 0.0); self.assertIsNone(self.n.in_bound); self.assertEqual(self.faults(), [])

    def test_invalid_twist_values(self):
        self.bind()
        for m, why in ((tw(float('nan')), 'NOT_FINITE'), (tw(float('inf')), 'NOT_FINITE'), (tw(.08, float('-inf')), 'NOT_FINITE'),
                       (tw(.21), 'LINEAR_X_RANGE'), (tw(-.5), 'LINEAR_X_RANGE'), (tw(.08, .61), 'ANGULAR_Z_RANGE')):
            self.send(tw()); t_ok = self.n.last_cmd_sim_t
            self.assertEqual(self.send(m), 0.0, why); self.assertEqual(self.n.latest_cmd.angular.z, 0.0)
            self.assertIn(f'cmd_input:INVALID_TWIST:{why}', self.faults()); self.assertEqual(self.n.last_cmd_sim_t, t_ok)
        m = tw(); m.linear.y = float('nan'); self.assertEqual(self.send(m), 0.0)
        time.sleep(.35); self.assertEqual(self.faults(), []); self.assertAlmostEqual(self.send(), .08)

    def test_rejected_motion_blocks_arming_but_rejected_zero_does_not(self):
        self.send(tw(0., 0.)); self.assertIsNone(self.n.in_drop_motion_t)          # settling, zero content
        self.send(tw(.08)); self.assertIsNotNone(self.n.in_drop_motion_t)          # settling, motion content
        self.n.in_drop_motion_t = None; self.bind(); self.send(tw(float('nan'))); self.assertIsNotNone(self.n.in_drop_motion_t)

    def test_output_nan_guard_even_with_gate_disabled(self):
        pub = []; self.n.pub_cmd_vel = types.SimpleNamespace(publish=pub.append)
        self.n.enabled = False; self.n.latest_cmd = tw(float('nan')); self.n.last_cmd_sim_t = self.n.get_clock().now().nanoseconds * 1e-9
        self.n.control_loop(); self.assertTrue(pub); self.assertTrue(all(math.isfinite(v) for v in (pub[-1].linear.x, pub[-1].angular.z)))
        self.assertEqual(pub[-1].linear.x, 0.0)


class GateInputDisabled(unittest.TestCase):
    def test_disabled_is_r10_behaviour(self):
        rclpy.init(); n = G.StallDetectorNode()
        try:
            n.cb_cmd_raw(tw(.12)); self.assertAlmostEqual(n.latest_cmd.linear.x, .12)
            self.assertEqual(n.input_status(), {'validation': 'DISABLED'}); self.assertEqual(n.input_faults(0.0), [])
        finally: n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    unittest.main(verbosity=2)
