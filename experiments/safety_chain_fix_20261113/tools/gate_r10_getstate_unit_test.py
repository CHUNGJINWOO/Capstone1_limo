#!/usr/bin/env python3
"""gate_r10_getstate_unit_test.py - SYNTHETIC in-process test of the r10 GetState retry (graph queries and the service client are faked).
usage: ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1 python3 tools/gate_r10_getstate_unit_test.py <gate.py> <out.json>"""
import importlib.util, json, sys, time
sys.dont_write_bytecode = True
import rclpy
from rclpy.parameter import Parameter
from types import SimpleNamespace
path, out = sys.argv[1], sys.argv[2]
spec = importlib.util.spec_from_file_location('gate_r10', path); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
rclpy.init(); R = []
def case(n, e, o): R.append(dict(id=n, expected=e, observed=o, verdict='PASS' if e == o else 'FAIL')); print(R[-1]['verdict'], n, o)
ov = [Parameter('motion_action_servers', value=['navigate_to_pose:bt_navigator']), Parameter('depth_mode', value='disabled'), Parameter('tf_checks', value=[''])]
orig = rclpy.node.Node.__init__
def init(self, name, **k): orig(self, name, parameter_overrides=ov, **k)
rclpy.node.Node.__init__ = init
try: n = G.StallDetectorNode()
finally: rclpy.node.Node.__init__ = orig
n.timer.cancel()
class Fut:
    def __init__(s): s.cb = []; s.res = None
    def add_done_callback(s, f): s.cb.append(f)
    def result(s): return s.res
    def finish(s, label): s.res = SimpleNamespace(current_state=SimpleNamespace(label=label)); [f(s) for f in s.cb]
calls = []
class Cli:
    def service_is_ready(s): return True
    def call_async(s, req): f = Fut(); calls.append(f); return f
n.gs_cli['bt_navigator'] = Cli(); n.get_publishers_info_by_topic = lambda t: []
cfg = n.act['navigate_to_pose']
n._act_poll(); case('G1_first_request_sent', 1, len(calls))
n._act_poll(); case('G2_no_duplicate_while_pending_lt_1s', 1, len(calls))
cfg['req_t'] = time.monotonic() - 1.2; n._act_poll(); case('G3_resend_after_1s_unanswered', (2, 1), (len(calls), cfg['retries']))
calls[0].finish('inactive'); case('G4_late_answer_to_abandoned_request_ignored', (None, True), (cfg['state'], cfg['state_pending']))
calls[1].finish('active'); case('G5_answer_to_current_request_used', ('active', False), (cfg['state'], cfg['state_pending']))
case('G6_status_exposes_retries', 1, n.nav_evidence_block()['servers']['navigate_to_pose']['get_state_retries'])
c = {k: sum(1 for r in R if r['verdict'] == k) for k in ('PASS', 'FAIL')}; print(c)
json.dump(dict(note='SYNTHETIC', gate=path, results=R, counts=c), open(out, 'w'), indent=1)
