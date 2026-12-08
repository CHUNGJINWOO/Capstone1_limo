#!/usr/bin/env python3
"""agent_server_contract_probe.py - READ-ONLY conformance probe of the CURRENT Codex Agent/Server safety functions against the Gate evidence contract
(docs/GATE_EVIDENCE_INTERFACE_CONTRACT_20261116.md). Imports fleet_control/agent/.../safety_protocol.py (pure Python) and
fleet_control/server/fleet_server/safety.py (SafetyMixin with a stub self) WITHOUT writing bytecode or any file in fleet_control.
Each case states what the contract requires and what the current code does:
  PASS             current code already satisfies the contract's safety requirement
  FAIL_UNSAFE      current code PERMITS something the contract forbids
  FAIL_BLOCKING    current code BLOCKS something the contract would allow (fail-closed, operability conflict)
usage: python3 -I tools/agent_server_contract_probe.py <repo_root> <out.json>"""
import importlib.util, json, sys, time
sys.dont_write_bytecode = True

root, out = sys.argv[1], sys.argv[2]
def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m
SP = load('sp', f'{root}/fleet_control/agent/limo_robot_agent/limo_robot_agent/safety_protocol.py')
SV = load('sv', f'{root}/fleet_control/server/fleet_server/safety.py')
R = []
def case(item, name, required, observed, ok_kind):
    R.append(dict(item=item, case=name, contract_requires=required, current_code=observed, verdict=ok_kind))

NOW = 1000.0; T = time.time()
def gate_msg(state='NORMAL', boot='g' * 32, epoch=3, latched=False, blocked=False, **kw):
    d = dict(state=state, boot_id=boot, fault_epoch=epoch, fault_latched=latched, cmd_blocked=blocked); d.update(kw); return d
def evaluate(msgs):
    tr = SP.GateObservationTracker()
    for i, m in enumerate(msgs): tr.on_message(m, now_mono=NOW - 0.1 * (len(msgs) - i))
    return tr.evaluate(now_mono=NOW)
OK_CTX = dict(allow_missions=True, motor_path_ok=True, op_ctx={'operation_mode': 'NAVIGATION', 'operation_revision': 1},
              map_ctx={'map_verified': True, 'map_version_id': 'm1', 'map_epoch': 1},
              loc_ctx={'localization_status': 'CONFIRMED', 'localization_map_version_id': 'm1', 'localization_epoch': 1},
              session_ctx={'connected': True, 'last_state_age_s': 0.1, 'safety_contract_version': SP.SAFETY_CONTRACT_VERSION, 'server_boot_id': 's1',
                           'lease': {'owner': 'op', 'epoch': 1, 'expires_at': T + 60}})
def nav(age=0.2, received=True, active=0, foreign=(), pubs=1):
    return dict(known=pubs >= 1, publishers=pubs, received_status_array=received, age_s=None if not received else age, active_count=active,
                active_goal_uuids=list(foreign), foreign_active_goal_uuids=list(foreign))
def permitted(gate_eval, nav2):
    ok, why = SP.compute_movement_permitted(gate_eval=gate_eval, nav2_goals=nav2, now_wall=T, **OK_CTX); return ok, why

# ---------------- item 4/1: status freshness, idle handling, Gate-observed idle
ok, why = permitted(evaluate([gate_msg()]), nav(age=0.2))
case(4, 'baseline_fresh_empty_status_gate_normal', 'may permit (Gate observed idle + NORMAL)', [ok, why], 'PASS' if ok else 'FAIL_BLOCKING')
ok, why = permitted(evaluate([gate_msg()]), nav(age=30.0))
case(4, 'idle_nav2_last_sample_30s_old', 'may permit when Gate reports writer-continuous idle proof (heartbeat fresh)', [ok, why], 'PASS' if ok else 'FAIL_BLOCKING')
ok, why = permitted(evaluate([gate_msg()]), nav(received=False))
case(1, 'fresh_nav2_never_published_gate_normal', 'may permit only with Gate E-L proof (not available to the Agent today)', [ok, why], 'PASS' if ok else 'FAIL_BLOCKING')
ok, why = permitted(evaluate([gate_msg()]), nav(age=0.2, pubs=2))
case(1, 'two_status_writers_fresh_empty', 'must block: writer identity ambiguous (impostor / relay / stale participant)', [ok, why], 'FAIL_UNSAFE' if ok else 'PASS')
# ---------------- item 2: attestation vs observation (no attestation field exists in the Agent today)
ok, why = permitted(evaluate([gate_msg(attestation='NOT_IMPLEMENTED')]), nav(age=0.2))
case(2, 'gate_attestation_not_implemented_field_ignored', 'Agent must not treat attestation presence/absence as idle proof', [ok, why], 'PASS')
# ---------------- item 3/5: boot / epoch / pending persistence
ev = evaluate([gate_msg(epoch=7), gate_msg(boot='h' * 32, epoch=1)])
ok, why = permitted(ev, nav(age=0.2))
case(3, 'gate_reboot_with_lower_epoch', 'new Gate boot = new generation; permit after new proof (high-water per gate boot)', [ok, why, ev['epoch_regressed'], ev['boot_changed']], 'PASS' if ok else 'FAIL_BLOCKING')
ev = evaluate([gate_msg(epoch=7), gate_msg(boot='h' * 32, epoch=9)])
ok, why = permitted(ev, nav(age=0.2))
case(3, 'gate_reboot_with_higher_epoch', 'permit only after new proof; old admissions invalid (checked at execution against context)', [ok, why, ev['boot_changed']], 'PASS' if ok else 'FAIL_BLOCKING')
ok, why = permitted(evaluate([gate_msg(epoch=None)]), nav(age=0.2))
case(5, 'r5_published_epoch_null_after_epoch_file_failure', 'must block', [ok, why], 'FAIL_UNSAFE' if ok else 'PASS')
ok, why = permitted(evaluate([gate_msg(state='FAILSAFE_SENSOR_TIMEOUT', latched=True, blocked=True, fault_epoch_pending=1)]), nav(age=0.2))
case(5, 'fault_state_with_epoch_pending', 'must block (fault state is published immediately)', [ok, why], 'FAIL_UNSAFE' if ok else 'PASS')
ok, why = permitted(evaluate([gate_msg(state='NORMAL', fault_epoch_pending=1)]), nav(age=0.2))
case(5, 'normal_state_with_epoch_pending', 'must block: an unpersisted epoch is not a confirmed generation', [ok, why], 'FAIL_UNSAFE' if ok else 'PASS')
# goal already active, Gate epoch moves after persistence -> Agent cancels
rec = {'safety_context': {'gate_boot_id': 'g' * 32, 'fault_epoch': 3, 'server_boot_id': 's1', 'lease_owner': 'op', 'lease_epoch': 1, 'operation_mode': 'NAVIGATION',
                          'operation_revision': 1, 'map_version_id': 'm1', 'map_epoch': 1, 'localization_status': 'CONFIRMED', 'localization_epoch': 1, 'expires_at': T + 60}}
ctx = {k: OK_CTX[k] for k in ('allow_missions', 'motor_path_ok', 'op_ctx', 'map_ctx', 'loc_ctx', 'session_ctx')}
r1 = SP.check_active_goal_safety(rec, gate_eval=evaluate([gate_msg(epoch=4)]), now_wall=T, **ctx)
r2 = SP.check_active_goal_safety(rec, gate_eval=evaluate([gate_msg(boot='h' * 32, epoch=3)]), now_wall=T, **ctx)
r3 = SP.check_active_goal_safety(rec, gate_eval=evaluate([gate_msg(state='FAILSAFE_SENSOR_TIMEOUT', latched=True, blocked=True)]), now_wall=T, **ctx)
case(3, 'active_goal_cancel_on_epoch_boot_or_fault', 'cancel own goal on epoch change, boot change, fault', [r1, r2, r3], 'PASS' if all([r1, r2, r3]) else 'FAIL_UNSAFE')
# ---------------- item 7: terminal / recovery (Agent side has no authenticated producer; recovery stays blocked)
case(7, 'agent_recovery_hint_ignored', 'recovery needs UUID terminal evidence (journal / Gate E-S / OM + lifecycle)', 'core._apply_recovery ignores hints (code read, 214-219)', 'PASS')
# ---------------- item 8: action scope
ok, why = permitted(evaluate([gate_msg()]), nav(age=0.2))
case(8, 'only_navigate_to_pose_observed', 'all motion action servers observed (follow_path, spin, ...)', 'ros_adapter._nav2_goals reads navigate_to_pose only (code read, 132-143)', 'FAIL_UNSAFE')
# ---------------- item 9 / 6: no Agent-side notion of Nav2 lifecycle or /cmd_vel freshness
ok, why = permitted(evaluate([gate_msg()]), nav(age=0.2))
case(6, 'nav2_lifecycle_pause_unknown_to_agent', 'no admission and Gate blocking while Nav2 PAUSE/RESUME is in progress', [ok, why], 'FAIL_UNSAFE' if ok else 'PASS')
# ---------------- Server safety_context (stub self)
class DB:
    def one(self, *a): return None
class Cfg: command_ttl_s = 10.0; offline_after_s = 5.0
class S(SV.SafetyMixin): pass
def server_ctx(gate, goals):
    s = S(); s.db = DB(); s.cfg = Cfg()
    s.robots = {'r': dict(online=True, reconciled=True, reconciliation_required=False, state_ts=time.time(),
                          agent={'protocol_version': 2, 'safety_contract_version': 1, 'boot_id': 'a1'},
                          state=dict(safety_gate=gate, operation_revision=1, operation_mode='NAVIGATION', map_epoch=1, localization_epoch=1, map_version_id='m1',
                                     localization_map_version_id='m1', map_verified=True, localization_status='CONFIRMED', execution={'active': None, 'nav2_goals': goals}))}
    return s.safety_context('r')
G = dict(status='NORMAL', fault_latched=False, cmd_blocked=False, movement_permitted=True, age_s=0.1, boot_id='g' * 32, fault_epoch=3)
case(4, 'server_idle_nav2_30s', 'may admit with Gate idle proof + fresh heartbeat', server_ctx(G, nav(age=30.0)), 'PASS' if server_ctx(G, nav(age=30.0)) else 'FAIL_BLOCKING')
case(5, 'server_gate_epoch_null', 'must not admit', server_ctx(dict(G, fault_epoch=None), nav(age=0.2)), 'PASS' if server_ctx(dict(G, fault_epoch=None), nav(age=0.2)) is None else 'FAIL_UNSAFE')
c = server_ctx(dict(G, fault_epoch_pending=1), nav(age=0.2))
case(5, 'server_normal_with_epoch_pending', 'must not admit', c, 'PASS' if c is None else 'FAIL_UNSAFE')
case(3, 'server_highwater_key', 'fault_epoch high-water keyed by gate_boot_id', 'service.py 107-122: keyed by agent boot (code read; runtime not exercised)', 'FAIL_BLOCKING')

tot = {}
for r in R: tot[r['verdict']] = tot.get(r['verdict'], 0) + 1
json.dump(dict(note='read-only probe of current Codex code; no fleet_control file written', results=R, totals=tot), open(out, 'w'), indent=1, default=str)
for r in R: print(f"{r['verdict']:14s} item{r['item']} {r['case']}  -> {str(r['current_code'])[:110]}")
print(tot)
