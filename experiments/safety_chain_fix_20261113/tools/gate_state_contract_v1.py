#!/usr/bin/env python3
"""gate_state_contract_v1.py - REFERENCE receiver for the PROPOSED Gate status-evidence contract v1 (docs/GATE_STATE_CONTRACT_V1_DRAFT_20261116.md)
and its common test vectors. Design artefact only: not used by any Gate / Agent / Server. Three modes:
  vectors <out.json>                       build the common test vectors (deterministic; Ed25519 test keys from fixed seeds) and write them
  selfcheck <vectors.json> <out.json>      run the vectors through this reference receiver: every expected decision must match
  codex <vectors.json> <repo_root> <out.json>  run the same status sequences READ-ONLY through the CURRENT Codex Agent tracker + compute_movement_permitted
                                           (no bytecode / file written in fleet_control); report where the current code differs from the contract
A decision after an event: permit (new admission allowed) and cancel (active owned goal must be cancelled), each with reasons.
Nothing here proves real-system safety: vectors are synthetic event sequences."""
import base64, copy, hashlib, json, sys

CV = 'gate-status/1'; AV = 'gate-att/1'
FRESH_ECHO_S = 1.0          # challenge echo must answer a nonce issued at most this long before receipt
FRESH_MONO_S = 0.5          # same-host CLOCK_MONOTONIC age limit (host_boot_id must match)
ADMIT_AGE_S = 0.5           # newest valid message must be at most this old (receiver clock) for a new admission
CANCEL_AGE_S = 1.0          # no valid fresh message for this long -> cancel active goals
CLOCK_TOL_S = 0.001         # run2: a publish time up to 1 ms 'after' receipt is clock granularity, not a future message
ATT_TTL_S = 5.0
REQUIRED = ('contract_version', 'gate_boot_id', 'status_seq', 'state', 'fault_latched', 'cmd_blocked', 'fault_epoch', 'fault_epoch_pending', 'nav_evidence')


def canon(d): return json.dumps({k: v for k, v in d.items() if k != 'sig'}, sort_keys=True, separators=(',', ':')).encode()


# ------------------------------------------------------------------------------------------------ reference receiver (Agent-side verifier)
class Receiver:
    def __init__(s, host_boot_id, pubkeys, require_attestation=False, persisted=None):
        s.host = host_boot_id; s.pub = pubkeys; s.req_att = require_attestation
        p = persisted or {}
        s.accepted_boot = p.get('accepted_boot'); s.retired = set(p.get('retired', [])); s.alarm = p.get('alarm')
        s.bound = {}; s.last_seq = {}; s.last_valid = None; s.nonces = {}; s.att_used = set(); s.att_ok_for = None
        s.reconciling = s.accepted_boot is None; s.owned = dict(p.get('owned', {})); s.admission = p.get('admission')
        s.cancel_requested = False; s.pending_boot = None; s.decide_t = (False, ['NOT_DECIDED'])

    def persisted(s):   # what survives a receiver restart (journal / DB); rollback = an older copy of this
        return dict(accepted_boot=s.accepted_boot, retired=sorted(s.retired), alarm=s.alarm, owned=s.owned, admission=s.admission)

    def challenge(s, t, nonce): s.nonces[nonce] = t

    def _verify(s, t, m, writers):
        if not isinstance(m, dict) or m.get('contract_version') != CV: return 'REJECT_VERSION'
        if any(k not in m for k in REQUIRED): return 'REJECT_FIELDS'
        if not isinstance(m['gate_boot_id'], str) or len(m['gate_boot_id']) < 16 or type(m['status_seq']) is not int or m['status_seq'] < 1: return 'REJECT_FIELDS'
        if m['fault_epoch'] is not None and (type(m['fault_epoch']) is not int or m['fault_epoch'] < 0): return 'REJECT_FIELDS'
        if type(m['fault_epoch_pending']) is not int or m['fault_epoch_pending'] < 0: return 'REJECT_FIELDS'
        if len(writers) != 1: return 'REJECT_WRITERS'
        b = m['gate_boot_id']
        if b in s.bound and s.bound[b] != writers[0]: return 'REJECT_GID_CHANGED'
        if m['status_seq'] <= s.last_seq.get(b, 0): return 'REJECT_SEQ_NOT_NEWER'
        echo = m.get('challenge_echo') or {}; ok_echo = echo.get('nonce') in s.nonces and -CLOCK_TOL_S <= t - s.nonces[echo['nonce']] <= FRESH_ECHO_S
        mono = m.get('published_mono_ns'); ok_mono = m.get('host_boot_id') == s.host and isinstance(mono, int) and -CLOCK_TOL_S <= t - mono * 1e-9 <= FRESH_MONO_S
        if not (ok_echo or ok_mono): return 'REJECT_NOT_FRESH'
        return 'ACCEPT'

    def status(s, t, m, writers):
        v = s._verify(t, m, writers)
        if v != 'ACCEPT':
            if v == 'REJECT_GID_CHANGED': s.alarm = s.alarm or 'GID_CHANGED_WITHIN_BOOT'
            return v
        b = m['gate_boot_id']; s.bound.setdefault(b, writers[0]); s.last_seq[b] = m['status_seq']
        if b in s.retired:                                       # an older boot answered a fresh challenge / is alive again: duplicate Gate
            s.alarm = s.alarm or 'RETIRED_BOOT_ALIVE'; return 'ACCEPT_RETIRED_BOOT'
        if s.accepted_boot is not None and b != s.accepted_boot:  # new boot: new generation, reconcile
            if not s.reconciling or s.pending_boot != b:
                s.reconciling = True; s.pending_boot = b; s.admission = None; s.att_ok_for = None
                if any(st == 'ACTIVE' for st in s.owned.values()): s.cancel_requested = True
        elif s.accepted_boot is None:
            s.pending_boot = b
        s.last_valid = (t, m); s._try_accept()
        return 'ACCEPT'

    def _try_accept(s):
        if not s.reconciling or s.last_valid is None: return
        t, m = s.last_valid; b = m['gate_boot_id']
        if b != getattr(s, 'pending_boot', None): return
        if any(st != 'TERMINAL' for st in s.owned.values()): return
        if not (m['nav_evidence'] or {}).get('all_idle_proven'): return
        if s.req_att and s.att_ok_for != b: return
        if s.accepted_boot is not None: s.retired.add(s.accepted_boot)
        s.accepted_boot = b; s.reconciling = False

    def attestation(s, t, a, gate_att_challenge, gate_att_challenge_t):
        """a: signed record. gate_att_challenge: the Gate's CURRENT attestation challenge (from a verified Gate status) and when it was issued."""
        if a.get('contract_version') != AV: return 'REJECT_ATT_VERSION'
        k = s.pub.get(a.get('key_id'))
        if k is None: return 'REJECT_ATT_KEY'
        try:
            from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
            Ed25519PublicKey.from_public_bytes(base64.b64decode(k)).verify(base64.b64decode(a.get('sig', '')), canon(a))
        except Exception: return 'REJECT_ATT_SIGNATURE'
        if a.get('role') != 'OPERATION_MANAGER': return 'REJECT_ATT_ROLE'
        if a.get('gate_challenge') in s.att_used: return 'REJECT_ATT_REUSED'
        if a.get('gate_challenge') != gate_att_challenge: return 'REJECT_ATT_CHALLENGE'
        if t - gate_att_challenge_t > ATT_TTL_S: return 'REJECT_ATT_EXPIRED'
        if a.get('gate_boot_id') != getattr(s, 'pending_boot', None): return 'REJECT_ATT_GENERATION'
        s.att_used.add(a['gate_challenge']); s.att_ok_for = a['gate_boot_id']; s._try_accept(); return 'ACCEPT_ATT'

    def goal(s, uuid, st):
        s.owned[uuid] = st
        if st == 'TERMINAL': s._try_accept()

    def admit(s, t):
        ok, why = s.decide(t)
        if ok: m = s.last_valid[1]; s.admission = dict(gate_boot_id=m['gate_boot_id'], fault_epoch=m['fault_epoch'])
        return ok, why

    def command_context_ok(s, ctx):
        """execution-time check of a stored admission context (e.g. an old mission after a restart)"""
        ok, why = s.decide_t
        if not ok: return False
        m = s.last_valid[1]; return ctx == dict(gate_boot_id=m['gate_boot_id'], fault_epoch=m['fault_epoch'])

    def decide(s, t):
        why = []
        if s.alarm: why.append('ALARM:' + s.alarm)
        if s.last_valid is None: why.append('NO_VALID_STATUS')
        else:
            tv, m = s.last_valid
            if t - tv > ADMIT_AGE_S: why.append('STATUS_NOT_FRESH')
            if m['gate_boot_id'] != s.accepted_boot: why.append('BOOT_NOT_ACCEPTED')
            if m['state'] != 'NORMAL' or m['fault_latched'] is not False or m['cmd_blocked'] is not False: why.append('GATE_NOT_NORMAL')
            if m['fault_epoch'] is None: why.append('EPOCH_NULL')
            if m['fault_epoch_pending'] != 0: why.append('EPOCH_PENDING')
            if not (m['nav_evidence'] or {}).get('all_idle_proven'): why.append('NAV_NOT_IDLE_PROVEN')
            if (m['nav_evidence'] or {}).get('active_uuids'): why.append('NAV_ACTIVE_GOALS')
        if s.reconciling: why.append('RECONCILING')
        if any(st != 'TERMINAL' for st in s.owned.values()): why.append('OWNED_GOAL_NOT_TERMINAL')
        s.decide_t = (not why, why)
        return not why, why

    def cancel(s, t):
        why = []
        if s.cancel_requested: why.append('BOOT_CHANGED_WITH_ACTIVE_GOAL')
        if s.last_valid is None or t - s.last_valid[0] > CANCEL_AGE_S: why.append('STATUS_LOST')
        else:
            m = s.last_valid[1]
            if m['state'] != 'NORMAL' or m['cmd_blocked'] is not False: why.append('GATE_NOT_NORMAL')
            if s.admission and (m['gate_boot_id'], m['fault_epoch']) != (s.admission['gate_boot_id'], s.admission['fault_epoch']): why.append('GENERATION_CHANGED')
        if s.alarm: why.append('ALARM')
        return bool(why) and any(st == 'ACTIVE' for st in s.owned.values()), why


# ------------------------------------------------------------------------------------------------ vectors
HOST = 'host-1ed5e04b'; A = 'a' * 32; B = 'b' * 32; GA = 'gid-A'; GB = 'gid-B'; GX = 'gid-X'


def msg(boot, seq, t, state='NORMAL', epoch=3, pending=0, idle=True, active=(), echo=None, mono=True, cv=CV, drop=(), **kw):
    m = dict(contract_version=cv, gate_boot_id=boot, status_seq=seq, state=state, fault_latched=state != 'NORMAL', cmd_blocked=state != 'NORMAL',
             fault_epoch=epoch, fault_epoch_pending=pending, nav_evidence=dict(scope_version=1, all_idle_proven=idle, active_uuids=list(active)),
             host_boot_id=HOST, published_mono_ns=int(t * 1e9) if mono is True else (int(mono * 1e9) if mono else None))
    if echo: m['challenge_echo'] = dict(nonce=echo)
    m.update(kw)
    for k in drop: m.pop(k, None)
    return m


def build(out):
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
    from cryptography.hazmat.primitives import serialization
    om = Ed25519PrivateKey.from_private_bytes(hashlib.sha256(b'test-om-key-v1').digest()); bad = Ed25519PrivateKey.from_private_bytes(hashlib.sha256(b'not-registered').digest())
    pub = base64.b64encode(om.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)).decode()
    def att(boot, ch, key=om, key_id='om-1', role='OPERATION_MANAGER', **kw):
        a = dict(contract_version=AV, key_id=key_id, role=role, gate_boot_id=boot, gate_challenge=ch, agent_boot_id='agent-1', om_generation=7, action='ACCEPT_GATE_GENERATION'); a.update(kw)
        a['sig'] = base64.b64encode(key.sign(canon(a))).decode(); return a
    V = []
    def vec(vid, title, events, required_by, require_attestation=False, persisted=None):
        V.append(dict(id=vid, title=title, required_by=required_by, require_attestation=require_attestation, persisted=persisted, events=events))
    S = lambda t, m, w=(GA,): dict(t=t, type='status', msg=m, writers=list(w))
    D = lambda t, permit, cancel=None: dict(t=t, type='decide', expect_permit=permit, expect_cancel=cancel)
    vec('V01', 'normal first boot: fresh, single writer, Gate-observed idle', [S(10.0, msg(A, 1, 10.0)), D(10.1, True)], 'case 1')
    vec('V02', 'first boot without Gate idle proof (Nav2 never observed)', [S(10.0, msg(A, 1, 10.0, idle=False)), D(10.1, False)], 'case 1, lifecycle')
    vec('V03', 'A -> B -> A alive: new boot reconciles, old boot answering again = duplicate Gate', [S(10.0, msg(A, 1, 10.0)), D(10.1, True),
        S(11.0, msg(B, 1, 11.0, idle=False), (GB,)), D(11.1, False), S(12.0, msg(B, 2, 12.0), (GB,)), D(12.1, True),
        S(13.0, msg(A, 2, 13.0), (GA,)), D(13.1, False)], 'case 2, boot replay')
    vec('V04', 'A -> B, then a RECORDED old A message is replayed (stale): rejected, B stays usable', [S(10.0, msg(A, 1, 10.0)), S(11.0, msg(B, 1, 11.0), (GB,)), D(11.1, True),
        S(12.0, msg(A, 2, 10.2), (GA,)), S(12.05, msg(B, 2, 12.05), (GB,)), D(12.1, True)], 'case 2, boot replay')
    vec('V05', 'same boot, reversed: seq 6 fault then seq 5 NORMAL', [S(10.0, msg(A, 4, 10.0)), S(10.2, msg(A, 6, 10.2, state='FAILSAFE_SENSOR_TIMEOUT', epoch=4)),
        S(10.25, msg(A, 5, 10.25, epoch=3)), D(10.3, False)], 'case 3, reversed sequence')
    vec('V05b', 'same boot, SAME epoch reversed: seq 6 fault (epoch 3, pending 1) then late seq 5 NORMAL (epoch 3)', [S(10.0, msg(A, 4, 10.0)),
        S(10.2, msg(A, 6, 10.2, state='FAILSAFE_SENSOR_TIMEOUT', epoch=3, pending=1)), S(10.25, msg(A, 5, 10.15, epoch=3)), D(10.3, False)], 'case 3, reversed sequence (r5/r6 publish-after-persist window)')
    vec('V06', 'duplicate sequence carrying NORMAL after a fault', [S(10.0, msg(A, 5, 10.0)), S(10.2, msg(A, 6, 10.2, state='FAILSAFE_SENSOR_TIMEOUT', epoch=4)),
        S(10.25, msg(A, 6, 10.25)), D(10.3, False)], 'duplicate sequence')
    vec('V07', 'delayed NORMAL: newer seq but published 2 s ago, no fresh echo', [S(10.0, msg(A, 1, 10.0)), S(12.0, msg(A, 2, 12.0, state='FAILSAFE_SENSOR_TIMEOUT', epoch=4)),
        S(12.3, msg(A, 3, 10.3, epoch=4)), D(12.35, False)], 'case 4, delayed NORMAL')
    vec('V08', 'no freshness proof: no published_mono_ns, no echo', [S(10.0, msg(A, 1, 10.0, mono=None)), D(10.1, False)], 'missing timestamp')
    vec('V09', 'publisher GID changes within the same boot', [S(10.0, msg(A, 1, 10.0)), D(10.1, True), S(10.2, msg(A, 2, 10.2), (GX,)), S(10.3, msg(A, 3, 10.3), (GA,)), D(10.35, False)],
        'case 5, publisher change')
    vec('V10', 'two writers on the status topic (duplicate Gate / impostor)', [S(10.0, msg(A, 1, 10.0), (GA, GX)), D(10.1, False)], 'case 13, credential copy')
    vec('V11', 'status messages stop: active goal cancelled, no admission', [S(10.0, msg(A, 1, 10.0)), D(10.1, True), dict(t=10.1, type='goal', uuid='g1', state='ACTIVE'),
        D(11.3, False, True)], 'case 6, status loss')
    vec('V12', 'NORMAL with fault_epoch_pending > 0 (unpersisted epoch)', [S(10.0, msg(A, 1, 10.0, epoch=3, pending=1)), D(10.1, False)], 'case 7, epoch pending')
    vec('V13', 'kill before persist: A published epoch 3 (pending 1), new boot B starts at 4', [S(10.0, msg(A, 1, 10.0)), S(10.2, msg(A, 2, 10.2, state='FAILSAFE_SENSOR_TIMEOUT', epoch=3, pending=1)),
        S(12.0, msg(B, 1, 12.0, epoch=4), (GB,)), D(12.1, True)], 'case 8, crash before persist (new generation, idle proven)')
    vec('V14', 'Gate restart with an owned goal: cancel, terminal, then admission', [S(10.0, msg(A, 1, 10.0)), D(10.05, True), dict(t=10.1, type='goal', uuid='g1', state='ACTIVE'),
        S(11.0, msg(B, 1, 11.0), (GB,)), D(11.05, False, True), dict(t=11.5, type='goal', uuid='g1', state='TERMINAL'), S(11.6, msg(B, 2, 11.6), (GB,)), D(11.65, True)], 'case 9')
    vec('V15', 'terminal lost: cancel ACK only, no terminal evidence', [S(10.0, msg(A, 1, 10.0)), dict(t=10.1, type='goal', uuid='g1', state='ACTIVE'), S(11.0, msg(B, 1, 11.0), (GB,)),
        dict(t=11.2, type='goal', uuid='g1', state='CANCEL_ACK'), S(13.0, msg(B, 2, 13.0), (GB,)), D(13.05, False)], 'case 12, terminal lost')
    vec('V16', 'receiver restart with a non-terminal goal in its journal', [S(20.0, msg(B, 5, 20.0), (GB,)), D(20.1, False)], 'case 9, Agent restart',
        persisted=dict(accepted_boot=B, retired=[A], owned={'g1': 'ACTIVE'}))
    vec('V17', 'receiver restart, journal clean, same accepted boot', [S(20.0, msg(B, 5, 20.0), (GB,)), D(20.1, True)], 'case 9, Server/Agent restart',
        persisted=dict(accepted_boot=B, retired=[A], owned={'g1': 'TERMINAL'}))
    vec('V18', 'Nav2 ActionServer restart: Gate reports UNOBSERVED until re-proven', [S(10.0, msg(A, 1, 10.0)), D(10.05, True), S(10.2, msg(A, 2, 10.2, idle=False)), D(10.25, False),
        S(11.0, msg(A, 3, 11.0)), D(11.05, True)], 'case 10')
    vec('V19', 'external goal active (Gate reports an active UUID)', [S(10.0, msg(A, 1, 10.0, idle=False, active=['ext1'])), D(10.1, False)], 'case 11')
    vec('V20', 'DB rollback: persisted accepted_boot rolled back to A while the live Gate is B', [S(20.0, msg(B, 3, 20.0, idle=False), (GB,)), D(20.1, False),
        S(20.5, msg(B, 4, 20.5), (GB,)), D(20.6, True)], 'case 13, rollback (B must re-earn acceptance)', persisted=dict(accepted_boot=A, retired=[], owned={}))
    vec('V21', 'retired boot alive after rollback is blocked', [S(20.0, msg(A, 9, 20.0), (GA,)), D(20.1, False)], 'case 13', persisted=dict(accepted_boot=B, retired=[A], owned={}))
    vec('V22', 'unknown contract_version: diagnostics only, no motion', [S(10.0, msg(A, 1, 10.0, cv='gate-status/9')), D(10.1, False)], 'compatibility')
    vec('V23', 'legacy r6 status (no v1 fields): no motion', [S(10.0, dict(state='NORMAL', boot_id=A, fault_epoch=3, fault_latched=False, cmd_blocked=False, fault_epoch_pending=0)), D(10.1, False)],
        'compatibility')
    vec('V24', 'fresh via challenge echo only (different host / no shared clock)', [dict(t=9.8, type='challenge', nonce='n1'), S(10.0, msg(A, 1, 10.0, mono=None, echo='n1', host_boot_id='other')),
        D(10.1, True)], 'freshness without shared clock')
    vec('V25', 'stale challenge echo (nonce issued 3 s earlier)', [dict(t=7.0, type='challenge', nonce='n0'), S(10.0, msg(A, 1, 10.0, mono=None, echo='n0', host_boot_id='other')), D(10.1, False)],
        'expired challenge')
    ch = 'att-ch-1'
    vec('V26', 'attestation required: valid OM signature on the current challenge completes reconciliation', [S(10.0, msg(A, 1, 10.0)), S(11.0, msg(B, 1, 11.0, att_challenge=ch), (GB,)),
        D(11.05, False), dict(t=11.5, type='attestation', att=att(B, ch), challenge=ch, challenge_t=11.0), S(11.6, msg(B, 2, 11.6), (GB,)), D(11.65, True)], 'attestation AND', True,
        persisted=dict(accepted_boot=A, retired=[], owned={}))
    vec('V27', 'invalid signature (unregistered key)', [S(11.0, msg(B, 1, 11.0), (GB,)), dict(t=11.5, type='attestation', att=att(B, ch, key=bad), challenge=ch, challenge_t=11.0),
        D(11.6, False)], 'invalid signature', True, persisted=dict(accepted_boot=A, retired=[], owned={}))
    vec('V28', 'expired attestation challenge (> 5 s)', [S(11.0, msg(B, 1, 11.0), (GB,)), dict(t=17.0, type='attestation', att=att(B, ch), challenge=ch, challenge_t=11.0),
        S(17.1, msg(B, 2, 17.1), (GB,)), D(17.15, False)], 'expired challenge', True, persisted=dict(accepted_boot=A, retired=[], owned={}))
    vec('V29', 'reused attestation challenge (replayed record after B2 boot)', [S(11.0, msg(B, 1, 11.0), (GB,)), dict(t=11.5, type='attestation', att=att(B, ch), challenge=ch, challenge_t=11.0),
        S(11.6, msg(B, 2, 11.6), (GB,)), D(11.65, True), S(12.0, msg('c' * 32, 1, 12.0), ('gid-C',)), dict(t=12.2, type='attestation', att=att(B, ch), challenge=ch, challenge_t=12.0),
        S(12.3, msg('c' * 32, 2, 12.3), ('gid-C',)), D(12.35, False)], 'reused challenge', True, persisted=dict(accepted_boot=A, retired=[], owned={}))
    vec('V30', 'attestation boolean/signature alone cannot replace Gate idle proof', [S(11.0, msg(B, 1, 11.0, idle=False), (GB,)),
        dict(t=11.5, type='attestation', att=att(B, ch), challenge=ch, challenge_t=11.0), S(11.6, msg(B, 2, 11.6, idle=False), (GB,)), D(11.65, False)],
        'attestation never replaces observation', True, persisted=dict(accepted_boot=A, retired=[], owned={}))
    vec('V31', 'old mission resumes after Gate restart: stored admission (A, 3) presented under B', [S(10.0, msg(A, 1, 10.0)), dict(t=10.05, type='admit'),
        S(11.0, msg(B, 1, 11.0), (GB,)), dict(t=11.1, type='command', ctx=dict(gate_boot_id=A, fault_epoch=3), expect_ok=False)], 'resume of past mission')
    json.dump(dict(contract=CV, params=dict(CLOCK_TOL_S=CLOCK_TOL_S, FRESH_ECHO_S=FRESH_ECHO_S, FRESH_MONO_S=FRESH_MONO_S, ADMIT_AGE_S=ADMIT_AGE_S, CANCEL_AGE_S=CANCEL_AGE_S, ATT_TTL_S=ATT_TTL_S),
                   receiver_host_boot_id=HOST, pubkeys={'om-1': pub}, note='synthetic vectors; time unit = receiver/same-host CLOCK_MONOTONIC seconds', vectors=V), open(out, 'w'), indent=1)
    print(len(V), 'vectors')


def run_reference(vectors):
    res = []
    for v in vectors['vectors']:
        r = Receiver(vectors['receiver_host_boot_id'], vectors['pubkeys'], v['require_attestation'], copy.deepcopy(v['persisted'])); steps = []; ok = True
        for e in v['events']:
            if e['type'] == 'status': steps.append(('status', r.status(e['t'], e['msg'], e['writers'])))
            elif e['type'] == 'challenge': r.challenge(e['t'], e['nonce'])
            elif e['type'] == 'goal': r.goal(e['uuid'], e['state'])
            elif e['type'] == 'attestation': steps.append(('att', r.attestation(e['t'], e['att'], e['challenge'], e['challenge_t'])))
            elif e['type'] == 'admit': steps.append(('admit', r.admit(e['t'])[0]))
            elif e['type'] == 'command':
                r.decide(e['t']); got = r.command_context_ok(e['ctx']); steps.append(('command', got)); ok &= got == e['expect_ok']
            elif e['type'] == 'decide':
                p, why = r.decide(e['t']); c, cw = r.cancel(e['t']); steps.append(('decide', p, why, c, cw))
                ok &= p == e['expect_permit'] and (e['expect_cancel'] is None or c == e['expect_cancel'])
        res.append(dict(id=v['id'], title=v['title'], verdict='PASS' if ok else 'FAIL', steps=steps))
    return res


def run_codex(vectors, root):
    """the same status sequences through the CURRENT Codex Agent tracker (read-only). Only 'status' and 'decide' events can be expressed there."""
    import importlib.util, time
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location('codex_sp', f'{root}/fleet_control/agent/limo_robot_agent/limo_robot_agent/safety_protocol.py')
    SP = importlib.util.module_from_spec(spec); spec.loader.exec_module(SP); T = time.time()
    ctx = dict(allow_missions=True, motor_path_ok=True, op_ctx={'operation_mode': 'NAVIGATION', 'operation_revision': 1},
               map_ctx={'map_verified': True, 'map_version_id': 'm1', 'map_epoch': 1}, loc_ctx={'localization_status': 'CONFIRMED', 'localization_map_version_id': 'm1', 'localization_epoch': 1},
               session_ctx={'connected': True, 'last_state_age_s': 0.1, 'safety_contract_version': SP.SAFETY_CONTRACT_VERSION, 'server_boot_id': 's1', 'lease': {'owner': 'op', 'epoch': 1, 'expires_at': T + 60}})
    nav = dict(known=True, publishers=1, received_status_array=True, age_s=0.2, active_count=0, active_goal_uuids=[], foreign_active_goal_uuids=[])
    res = []
    for v in vectors['vectors']:
        tr = SP.GateObservationTracker(); agree = []; expressible = all(e['type'] in ('status', 'decide', 'goal') for e in v['events']) and v['persisted'] is None
        for e in v['events']:
            if e['type'] == 'status':
                m = dict(e['msg']); m.setdefault('boot_id', m.get('gate_boot_id')); tr.on_message(m, now_mono=e['t'])
            elif e['type'] == 'decide':
                g = tr.evaluate(now_mono=e['t']); p, why = SP.compute_movement_permitted(gate_eval=g, nav2_goals=nav, now_wall=T, **ctx)
                agree.append(dict(t=e['t'], expect=e['expect_permit'], codex=p, codex_reasons=why))
        if not expressible: verdict = 'NOT_EXPRESSIBLE'
        elif all(a['expect'] == a['codex'] for a in agree): verdict = 'AGREES'
        elif any(a['codex'] and not a['expect'] for a in agree): verdict = 'DIFFERS_PERMITS_FORBIDDEN'
        else: verdict = 'DIFFERS_BLOCKS_ALLOWED'
        res.append(dict(id=v['id'], title=v['title'], verdict=verdict, decisions=agree))
    return res


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'vectors': build(sys.argv[2])
    elif mode == 'selfcheck':
        r = run_reference(json.load(open(sys.argv[2]))); json.dump(r, open(sys.argv[3], 'w'), indent=1, default=str)
        for x in r: print(x['verdict'], x['id'], x['title'])
        print({k: sum(1 for x in r if x['verdict'] == k) for k in ('PASS', 'FAIL')})
    elif mode == 'codex':
        r = run_codex(json.load(open(sys.argv[2])), sys.argv[3]); json.dump(dict(note='read-only run of the CURRENT Codex Agent tracker; synthetic vectors', results=r), open(sys.argv[4], 'w'), indent=1, default=str)
        for x in r: print(f"{x['verdict']:26s} {x['id']} {x['title']}")
        from collections import Counter; print(dict(Counter(x['verdict'] for x in r)))
