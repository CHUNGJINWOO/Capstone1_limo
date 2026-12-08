#!/usr/bin/env python3
"""gate_r9_cliff_unit_test.py - deterministic in-process tests of the r9 cliff input (no spinning; methods called directly; graph check faked).
SYNTHETIC: messages are hand-made JSON in the observer's 'cliff-observation/0-sim' format. Not Gazebo, not a sensor test.
usage: ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1 python3 tools/gate_r9_cliff_unit_test.py <gate.py> <out.json>"""
import importlib.util, json, os, sys, time
sys.dont_write_bytecode = True
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
path, out = sys.argv[1], sys.argv[2]
spec = importlib.util.spec_from_file_location('gate_r9', path); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
rclpy.init()
R = []
def node(**kw):
    p = dict(cliff_observation_topic='/cliff_detection/sim_observation', cliff_ttl_sec=0.5, depth_mode='disabled', tf_checks=['']); p.update(kw)
    ov = [Parameter(k, value=v) for k, v in p.items()]; orig = rclpy.node.Node.__init__
    def init(self, name, **k2): orig(self, name, parameter_overrides=ov, **k2)
    rclpy.node.Node.__init__ = init
    try: n = G.StallDetectorNode()
    finally: rclpy.node.Node.__init__ = orig
    n.timer.cancel(); n.cliff['graph'] = []; return n
def msg(state, src=None, contract='cliff-observation/0-sim', **kw):
    d = dict(contract=contract, state=state, reason='synthetic', **kw)
    if src is not None: d['source_stamp'] = src
    return String(data=json.dumps(d))
def case(name, expected, observed):
    R.append(dict(id=name, expected=expected, observed=observed, verdict='PASS' if expected == observed else 'FAIL')); print(R[-1]['verdict'], name, observed)
def kinds(f): return sorted({x.split(':')[1] for x in f})
T = 1000.0
n = node(); n.cliff_cmd_vx = 0.0
case('C01_no_message_stationary_no_fault_not_ready', ([], False), (n.cliff_faults(T), n.cliff_fresh(T)))
n.cliff_cmd_vx = 0.15; case('C02_no_message_forward_fault', ['FORWARD_WITHOUT_GROUND'], kinds(n.cliff_faults(T)))
n._on_cliff(msg('GROUND_OBSERVED', T - 0.05)); case('C03_fresh_ground_forward_ok', [], n.cliff_faults(T))
n._on_cliff(msg('UNKNOWN')); case('C04_unknown_forward_fault', ['FORWARD_WITHOUT_GROUND'], kinds(n.cliff_faults(T)))
n.cliff_cmd_vx = 0.0; case('C05_unknown_stationary_no_fault', [], n.cliff_faults(T))
n._on_cliff(msg('CLIFF_CANDIDATE', T - 0.04, nearest_drop_x_m=0.89)); case('C06_candidate_stationary_fault', ['CLIFF_CANDIDATE'], kinds(n.cliff_faults(T)))
n.cliff_cmd_vx = 0.15; case('C07_candidate_forward_both', ['CLIFF_CANDIDATE', 'FORWARD_WITHOUT_GROUND'], kinds(n.cliff_faults(T)))
n._on_cliff(msg('GROUND_OBSERVED', T - 0.04)); case('C08_repeated_source_stamp_invalid', ('INVALID', ['FORWARD_WITHOUT_GROUND']), (n.cliff['state'], kinds(n.cliff_faults(T))))
n._on_cliff(msg('GROUND_OBSERVED', T - 0.01, contract='other')); case('C09_wrong_contract_invalid', 'INVALID', n.cliff['state'])
case('C09b_invalid_is_not_fresh', False, n.cliff_fresh(T))
n = node(); n.cliff_cmd_vx = 0.15
n._on_cliff(msg('GROUND_OBSERVED', T - 0.9)); case('C10_old_sample_time_stale', (False, ['FORWARD_WITHOUT_GROUND']), (n.cliff_fresh(T), kinds(n.cliff_faults(T))))
n._on_cliff(msg('GROUND_OBSERVED', T - 0.02)); n.cliff['rx'] = time.monotonic() - 0.8
case('C11_receive_age_stale', (False, ['FORWARD_WITHOUT_GROUND']), (n.cliff_fresh(T), kinds(n.cliff_faults(T))))
n._on_cliff(msg('GROUND_OBSERVED', T - 0.01)); n.cliff['graph'] = ['cliff:PUBLISHERS:2']
case('C12_two_publishers_fault_even_with_ground', ['PUBLISHERS'], kinds(n.cliff_faults(T)))
n.cliff['graph'] = []; n._on_cliff(String(data='{bad json')); case('C13_unparsable_invalid', 'INVALID', n.cliff['state'])
n._on_cliff(msg('GROUND_OBSERVED')); case('C14_ground_without_source_stamp_invalid', 'INVALID', n.cliff['state'])
n.cliff_cmd_vx = 0.015; n._on_cliff(msg('UNKNOWN')); case('C15_below_eps_creep_not_vetoed', [], n.cliff_faults(T))
d = node(cliff_observation_topic=''); d.cliff_cmd_vx = 0.3; case('C16_disabled_no_effect', ([], None), (d.cliff_faults(T), d.cliff_block(T)))
c = {k: sum(1 for r in R if r['verdict'] == k) for k in ('PASS', 'FAIL')}; print(c)
json.dump(dict(note='SYNTHETIC unit test of the r9 cliff input', gate=path, results=R, counts=c), open(out, 'w'), indent=1)
