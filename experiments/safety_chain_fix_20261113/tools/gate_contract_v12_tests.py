"""gate_contract_v12_tests.py - tests for the DESIGN-ONLY v1.2 model (tools/gate_contract_v12_model.py). No ROS / hardware.
Expected values come from the v1.2 contract text (docs/GATE_STATE_CONTRACT_V1_2_DRAFT_20261116.md), written before running, NOT from model output.
Part A re-expresses the 20 independent v1.1 review tests (experiments/gate_v11_independent_20261116_L9p3/review_tests.py) with the same intent.
Part R adds regressions. KNOWN_RISK tests document unresolved risks and are reported separately, never as PASS.
Keys are fixed test fixtures; injected premises (verified_*, writers, registry) are NOT authentication.
usage: PYTHONDONTWRITEBYTECODE=1 python3 -I tools/gate_contract_v12_tests.py"""
import base64, copy, json, os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
import gate_contract_v12_model as v

H = 'a' * 32; G = 'b' * 32; G2 = 'e' * 32; U = 'd' * 32; U2 = 'f' * 32; AB = 'agent-boot-1'; T = 10_000_000_000; S = 1_000_000_000
GATE = Ed25519PrivateKey.from_private_bytes(bytes(range(32))); OM = Ed25519PrivateKey.from_private_bytes(bytes(range(1, 33)))
ATTACKER = Ed25519PrivateKey.from_private_bytes(bytes(reversed(range(32))))
REG = {'gate-1': ('GATE', GATE.public_key(), T + 3600 * S), 'om-1': ('OPERATION_MANAGER', OM.public_key(), T + 3600 * S)}
N = lambda i: format(i, '032x')


def st(seq=1, t=T, **kw):
    d = dict(contract_version=v.SV, gate_boot_id=G, status_seq=seq, fault_epoch=1, fault_epoch_pending=0, published_mono_ns=t, host_boot_id=H, state='NORMAL',
             fault_latched=False, cmd_blocked=False, nav_evidence=dict(scope_version=1, all_idle_proven=True, active_uuids=[]))
    d.update(kw); return d


def rx(m, msg, now=None, writers=('gid-1',), **kw):
    return m.receive(json.dumps(msg), msg['published_mono_ns'] if now is None else now, writers=list(writers), **kw)


def gate_att(m, msg, nonce, key=GATE, key_id='gate-1', now=T, **over):
    m.challenge(nonce, now)
    r = dict(contract_version=v.AV, kind='GATE_STATUS', key_id=key_id, gate_boot_id=msg['gate_boot_id'], status_seq=msg['status_seq'], status_digest=v.status_digest(msg),
             safety_digest=v.safety_digest(msg), fault_epoch=msg['fault_epoch'], nonce=nonce, agent_boot_id=AB)
    r.update(over); r['sig'] = base64.b64encode(key.sign(v.canon(r))).decode(); return r


def om_rec(m, msg, nonce, key=OM, key_id='om-1', now=T):
    m.challenge(nonce, now)
    r = dict(contract_version=v.AV, kind='ACCEPT_GATE_GENERATION', key_id=key_id, gate_boot_id=msg['gate_boot_id'], safety_digest=v.safety_digest(msg), nonce=nonce, agent_boot_id=AB, om_generation=7)
    r['sig'] = base64.b64encode(key.sign(v.canon(r))).decode(); return r


def ready(**kw):
    m = v.Model(H, AB, REG, **kw); msg = st(); assert rx(m, msg); assert m.verify_gate_attestation(gate_att(m, msg, N(1)), T); return m, msg


def send(m, cid='c1', uuid=U, now=T):
    u = m.reserve(cid, 'id-' + cid, now, uuid, verified_nav_observation=True)
    if u is None: return None
    m.journal_saved(u); return u if m.may_send(u, now, verified_nav_observation=True) else None


class A(unittest.TestCase):                                   # re-expressed v1.1 independent review
    def test_a01_conditional_admission(self): m, _ = ready(); self.assertTrue(m.admitted(T, verified_nav_observation=True))
    def test_a02_missing_nav_observation_blocks(self): m, _ = ready(); self.assertFalse(m.admitted(T, verified_nav_observation=False))
    def test_a03_fault_before_submit_denied(self):
        m, _ = ready(); self.assertTrue(rx(m, st(2, state='FAULT', cmd_blocked=True, fault_latched=True))); self.assertIsNone(m.reserve('c1', 'i', T, U, verified_nav_observation=True))
    def test_a04_fault_after_submit_cancels_reserved_uuid(self):          # v1.1 FAIL 1
        m, _ = ready(); self.assertEqual(send(m), U); self.assertTrue(rx(m, st(2, state='FAULT', cmd_blocked=True, fault_latched=True))); self.assertEqual(m.cancel_targets(T), [U])
    def test_a05_repeated_submit_reserves_once(self):                     # v1.1 FAIL 2
        m, _ = ready(); self.assertEqual(send(m), U); self.assertIsNone(m.reserve('c2', 'id-c2', T, U2, verified_nav_observation=True))
    def test_a06_pending_cancel_ack_terminal_loss(self):
        m, _ = ready(); send(m); m.goal_response(U, 'ACCEPTED'); self.assertTrue(rx(m, st(2, fault_epoch_pending=1))); self.assertEqual(m.cancel_targets(T), [U])
        self.assertTrue(m.cancel_requested(U)); self.assertTrue(m.cancel_ack(U)); self.assertEqual(m.goals[U]['state'], 'CANCEL_ACKED'); self.assertIsNone(m.reserve('c2', 'i2', T, U2, verified_nav_observation=True))
    def test_a07_prior_boot_not_restored(self):
        m, _ = ready(); self.assertTrue(rx(m, st(1, gate_boot_id=G2), writers=('gid-2',))); self.assertTrue(rx(m, st(2))); self.assertFalse(m.admitted(T, verified_nav_observation=True))
    def test_a08_sequence_replay_after_snapshot(self):
        m, _ = ready(); q = v.Model(H, AB, REG, restored=m.snapshot()); self.assertFalse(rx(q, st())); self.assertIsNone(q.reserve('c1', 'i', T, U, verified_nav_observation=True))
    def test_a09_nonce_reuse_and_expiry(self):
        m, msg = ready(); self.assertFalse(m.verify_gate_attestation(gate_att(m, msg, N(1)), T))
        q = v.Model(H, AB, REG); self.assertTrue(rx(q, st())); r = gate_att(q, st(), N(2)); self.assertFalse(q.verify_gate_attestation(r, T + S + 1))
    def test_a10_wrong_key_not_trusted(self):                             # v1.1 FAIL 3
        m = v.Model(H, AB, REG); msg = st(); rx(m, msg)
        self.assertFalse(m.verify_gate_attestation(gate_att(m, msg, N(3), key=ATTACKER, key_id='attacker'), T))
        self.assertFalse(m.verify_gate_attestation(gate_att(m, msg, N(4), key=ATTACKER, key_id='gate-1'), T))
        self.assertFalse(m.verify_gate_attestation(gate_att(m, msg, N(5), key=OM, key_id='om-1'), T))         # right key, wrong role
    def test_a11_missing_signature_blocks(self): m = v.Model(H, AB, REG); rx(m, st()); self.assertIsNone(m.reserve('c1', 'i', T, U, verified_nav_observation=True))
    def test_a12_status_content_must_be_signed(self):                     # v1.1 FAIL 4
        m = v.Model(H, AB, REG); msg = st(fault_epoch=42); rx(m, msg); signed_for_other = st(fault_epoch=1)
        r = gate_att(m, msg, N(6)); r2 = dict(r); r2.pop('sig'); r2['status_digest'] = v.status_digest(signed_for_other); r2['safety_digest'] = v.safety_digest(signed_for_other); r2['fault_epoch'] = 1
        r2['sig'] = base64.b64encode(GATE.sign(v.canon(r2))).decode(); m.challenge(N(7), T); r2['nonce'] = N(7)
        self.assertFalse(m.verify_gate_attestation(r2, T))
    def test_a13_bad_sequence_types(self):
        for val in (True, 1.0, '1', None, -1, 2 ** 64):
            with self.subTest(val=val): self.assertFalse(rx(v.Model(H, AB, REG), st(status_seq=val)))
    def test_a14_corrupt_nav_evidence(self):
        for bad in (None, [], {}, 'bad'):
            with self.subTest(bad=bad): self.assertFalse(rx(v.Model(H, AB, REG), st(nav_evidence=bad)))
    def test_a15_cross_host_monotonic(self): self.assertFalse(rx(v.Model(H, AB, REG), st(host_boot_id='f' * 32), same_host_namespace=False))
    def test_a16_gid_change_and_two_writers(self):                        # v1.1 SKIP -> writers are now an (injected) input
        m, _ = ready(); self.assertFalse(rx(m, st(2), writers=('gid-1', 'gid-x'))); self.assertFalse(rx(m, st(3), writers=('gid-x',)))
        self.assertEqual(m.alarm, 'GID_CHANGED_WITHIN_BOOT'); self.assertFalse(m.admitted(T, verified_nav_observation=True))
    def test_a17_old_goal_not_auto_replayed(self):
        m, _ = ready(); send(m); m.goal_response(U, 'ACCEPTED'); q = v.Model(H, AB, REG, restored=m.snapshot()); msg = st(2); rx(q, msg)
        q.verify_gate_attestation(gate_att(q, msg, N(8)), T); self.assertEqual(q.goals[U]['state'], 'RECONCILIATION_REQUIRED'); self.assertIsNone(q.reserve('c2', 'i2', T, U2, verified_nav_observation=True))
    def test_a18_source_age_rechecked_at_submit(self):                    # v1.1 FAIL 5
        m = v.Model(H, AB, REG); msg = st(); now = T + 500_000_000; self.assertTrue(rx(m, msg, now)); self.assertTrue(m.verify_gate_attestation(gate_att(m, msg, N(9), now=now), now))
        self.assertIsNone(m.reserve('c1', 'i', T + 900_000_000, U, verified_nav_observation=True))
    def test_a19_healthy_heartbeat_does_not_cancel(self):                 # v1.1 FAIL 6
        m, _ = ready(); send(m); m.goal_response(U, 'ACCEPTED'); self.assertTrue(rx(m, st(2, t=T + 100_000_000))); self.assertEqual(m.cancel_targets(T + 100_000_000), [])
    def test_a20_forged_snapshot_fails_closed(self):                      # v1.1 FAIL 7
        try: m = v.Model(H, AB, REG, restored={'high': {G: 'not-an-int'}, 'boot': G})
        except Exception: self.fail('corrupt snapshot raised')
        self.assertTrue(m.corrupt); self.assertFalse(rx(m, st())); self.assertIsNone(m.reserve('c1', 'i', T, U, verified_nav_observation=True))


class R(unittest.TestCase):                                   # new regressions
    def test_r01_consecutive_goals_only_after_terminal(self):
        m, _ = ready(); self.assertEqual(send(m), U); m.goal_response(U, 'ACCEPTED'); self.assertIsNone(send(m, 'c2', U2))
        m.terminal(U, verified_terminal=True); msg = st(2); rx(m, msg); m.verify_gate_attestation(gate_att(m, msg, N(10)), T); self.assertEqual(send(m, 'c2', U2), U2)
    def test_r02_duplicate_command_id(self):
        m, _ = ready(); self.assertEqual(send(m, 'c1', U), U); self.assertEqual(m.reserve('c1', 'id-c1', T, U2, verified_nav_observation=True), U)
        self.assertEqual(len(m.goals), 1); self.assertIsNone(m.reserve('c1', 'other-identity', T, U2, verified_nav_observation=True)); self.assertEqual(m.alarm, 'COMMAND_IDENTITY_CONFLICT')
    def test_r03_fault_right_after_send_and_lost_response(self):
        m, _ = ready(); send(m); m.goal_response(U, 'LOST'); self.assertTrue(rx(m, st(2, state='FAULT', cmd_blocked=True, fault_latched=True))); self.assertEqual(m.cancel_targets(T), [U])
    def test_r04_heartbeat_keeps_session_safety_change_drops_it(self):
        m, _ = ready(); rx(m, st(2, t=T + 100_000_000)); self.assertTrue(m.admitted(T + 100_000_000, verified_nav_observation=True))
        rx(m, st(3, t=T + 200_000_000, fault_epoch_pending=1)); rx(m, st(4, t=T + 300_000_000)); self.assertFalse(m.admitted(T + 300_000_000, verified_nav_observation=True))
    def test_r05_snapshot_corruption_variants(self):
        m, _ = ready(); good = m.snapshot()
        bads = [[], {'schema': 'x'}, dict(good, extra=1), dict(good, high={G: -1}), dict(good, goals={U: {'state': 'FLYING', 'command_id': 'c', 'admission': {}}}), dict(good, commands={'c': {'identity': 'i'}})]
        for b in bads:
            with self.subTest(b=str(b)[:40]):
                q = v.Model(H, AB, REG, restored=b); self.assertTrue(q.corrupt); self.assertFalse(rx(q, st(9))); self.assertIsNone(q.reserve('c9', 'i', T, U2, verified_nav_observation=True))
    def test_r05b_missing_snapshot_when_required(self):           # run2: added after run1 (None was wrongly listed as a corrupt snapshot)
        q = v.Model(H, AB, REG, restored=None, snapshot_required=True); self.assertTrue(q.corrupt); self.assertFalse(rx(q, st())); self.assertIsNone(q.reserve('c1', 'i', T, U, verified_nav_observation=True))
    def test_r06_past_message_after_restart(self):
        m, _ = ready(); [rx(m, st(i, t=T)) for i in (2, 3, 4, 5)]; q = v.Model(H, AB, REG, restored=m.snapshot())
        self.assertFalse(rx(q, st(5))); self.assertTrue(rx(q, st(6))); self.assertFalse(q.admitted(T, verified_nav_observation=True))     # needs a NEW attestation after restart
    def test_r07_attestation_expiry_blocks_admission_not_running_goal(self):
        m, _ = ready(); send(m); m.goal_response(U, 'ACCEPTED'); t2 = T + 1_100_000_000; rx(m, st(2, t=t2))
        self.assertFalse(m.admitted(t2, verified_nav_observation=True)); self.assertEqual(m.cancel_targets(t2), [])
    def test_r08_terminal_loss_needs_verified_terminal(self):
        m, _ = ready(); send(m); m.goal_response(U, 'ACCEPTED'); m.terminal_lost(U); self.assertEqual(m.cancel_targets(T), [U])
        self.assertFalse(m.terminal(U, verified_terminal=False)); self.assertIsNone(m.reserve('c2', 'i2', T, U2, verified_nav_observation=True))
    def test_r09_late_acceptance_after_cancel_request(self):
        m, _ = ready(); send(m); m.cancel_requested(U); m.goal_response(U, 'ACCEPTED'); self.assertEqual(m.goals[U]['state'], 'CANCEL_REQUESTED')
    def test_r10_journal_failure_never_sent(self):
        m, _ = ready(); u = m.reserve('c1', 'i', T, U, verified_nav_observation=True); m.journal_saved(u, ok=False); self.assertFalse(m.may_send(u, T, verified_nav_observation=True))
        self.assertEqual(m.goals[U]['state'], 'WITHDRAWN')
    def test_r11_fault_between_reserve_and_send(self):
        m, _ = ready(); u = m.reserve('c1', 'i', T, U, verified_nav_observation=True); m.journal_saved(u); rx(m, st(2, state='FAULT', cmd_blocked=True, fault_latched=True))
        self.assertFalse(m.may_send(u, T, verified_nav_observation=True)); self.assertEqual(m.goals[U]['state'], 'WITHDRAWN'); self.assertEqual(m.cancel_targets(T), [])
    def test_r12_status_loss(self):
        m, _ = ready(); send(m); m.goal_response(U, 'ACCEPTED'); self.assertEqual(m.cancel_targets(T + 1_100_000_000), [U]); self.assertFalse(m.admitted(T + 1_100_000_000, verified_nav_observation=True))
    def test_r13_generation_change_needs_om_decision(self):
        m, _ = ready(); b = st(1, gate_boot_id=G2); rx(m, b, writers=('gid-2',)); self.assertEqual(m.accepted_boot, G)
        self.assertFalse(m.verify_om_record(om_rec(m, b, N(11), key=GATE, key_id='gate-1'), T)); self.assertEqual(m.accepted_boot, G)
        self.assertTrue(m.verify_om_record(om_rec(m, b, N(12)), T)); self.assertEqual(m.accepted_boot, G2); self.assertIn(G, m.retired)
    def test_r14_registry_cannot_be_extended_by_caller(self):
        reg = dict(REG); m = v.Model(H, AB, reg); reg['attacker'] = ('GATE', ATTACKER.public_key(), T + S); msg = st(); rx(m, msg)
        self.assertFalse(m.verify_gate_attestation(gate_att(m, msg, N(13), key=ATTACKER, key_id='attacker'), T))
    def test_r15_physical_block_independent(self):
        self.assertTrue(v.physical_output_blocked(st(state='FAULT', cmd_blocked=True, fault_latched=True))); self.assertTrue(v.physical_output_blocked(None)); self.assertFalse(v.physical_output_blocked(st()))
    def test_r16_om_record_cannot_replace_idle_observation(self):
        m, _ = ready(); b = st(1, gate_boot_id=G2, nav_evidence=dict(scope_version=1, all_idle_proven=False, active_uuids=[])); rx(m, b, writers=('gid-2',))
        m.verify_om_record(om_rec(m, b, N(14)), T); self.assertEqual(m.accepted_boot, G)
    def test_r17_retired_boot_alive_alarm(self):
        m, _ = ready(); b = st(1, gate_boot_id=G2); rx(m, b, writers=('gid-2',)); m.verify_om_record(om_rec(m, b, N(15)), T); self.assertFalse(rx(m, st(7)))
        self.assertEqual(m.alarm, 'RETIRED_BOOT_ALIVE')


class KnownRisk(unittest.TestCase):                           # documented, unresolved: NOT counted as PASS
    def test_k01_two_agents_can_both_reserve(self):
        a, _ = ready(); b, _ = ready(); ua = send(a, 'c1', U); ub = send(b, 'c9', U2)
        print('KNOWN_RISK k01: two independent Agent processes each reserve a goal (no cross-process / cross-host exclusion in v1.2):', ua is not None and ub is not None, flush=True)


if __name__ == '__main__':
    unittest.main(verbosity=2)
