"""gate_contract_v12_model.py - DESIGN-ONLY state machines for the Gate status-evidence contract v1.2 candidate
(docs/GATE_STATE_CONTRACT_V1_2_DRAFT_20261116.md). No ROS, motor, network or production trust. Not an operational safety boundary.

Injected TEST PREMISES (named verified_* / writers / key registry) stand in for things that need real implementations:
  writers               = DDS graph view of status publishers (per-sample identity needs rclcpp; authentication needs SROS2)
  verified_terminal     = the Agent itself observed the goal's result response (not a cancel ACK, not an empty status)
  key registry          = trusted, out-of-band provisioned keys {key_id: (role, public_key, not_after_ns)}; caller can never add a key
Cryptography (Ed25519 verify) is really exercised; WHO holds which key is a premise.

Four independent machines:
  A  admission       - may a NEW goal be reserved/sent now?
  B  cancel          - which OWNED goal UUIDs must be cancelled now (safety-evidence loss / fault / generation change)?
  C  terminal/recon  - lifecycle of each owned UUID: RESERVED -> JOURNALED -> SENT -> ACCEPTED|REJECTED|RESPONSE_UNKNOWN -> CANCEL_REQUESTED
                       -> CANCEL_ACKED -> TERMINAL (verified only); WITHDRAWN (never sent); unknown outcome = RECONCILIATION_REQUIRED
  D  physical block  - the Gate's own output decision (zero command); never relaxed by A/B/C (see physical_output_blocked)
"""
import base64, hashlib, json, re, threading

MAX_U64 = (1 << 64) - 1
HEX32 = re.compile(r'^[0-9a-f]{32}$')
SV, AV, SNAPV = 'gate-status/1.2', 'gate-att/1.2', 'v12-snapshot/1'
SRC_AGE_NS = 500_000_000          # source (publish) age limit, checked at receipt AND again at reservation / send
RX_AGE_NS = 500_000_000           # receiver-side age of the newest valid status for a new admission
LOSS_NS = 1_000_000_000           # no valid status this long -> safety evidence lost (cancel owned goals)
NONCE_TTL_NS = 1_000_000_000      # agent challenge nonce lifetime
SAFETY_FIELDS = ('gate_boot_id', 'fault_epoch', 'fault_epoch_pending', 'state', 'fault_latched', 'cmd_blocked', 'nav_evidence')
LIVE = ('RESERVED', 'JOURNALED', 'SENT', 'ACCEPTED', 'RESPONSE_UNKNOWN', 'CANCEL_REQUESTED', 'CANCEL_ACKED')
SENT_LIKE = ('SENT', 'ACCEPTED', 'RESPONSE_UNKNOWN', 'CANCEL_REQUESTED', 'CANCEL_ACKED')
DONE = ('TERMINAL', 'WITHDRAWN', 'REJECTED')


class Invalid(ValueError): pass


def uint(v, low=0):
    if type(v) is not int or not low <= v <= MAX_U64: raise Invalid('uint64')
    return v


def canon(d): return json.dumps(d, sort_keys=True, separators=(',', ':'), ensure_ascii=True).encode()


def safety_digest(m): return hashlib.sha256(canon({k: m[k] for k in SAFETY_FIELDS})).hexdigest()


def status_digest(m): return hashlib.sha256(canon(m)).hexdigest()


def parse(raw):
    def unique(pairs):
        d = {}
        for k, v in pairs:
            if k in d: raise Invalid('duplicate field')
            d[k] = v
        return d
    try:
        if not isinstance(raw, str) or len(raw.encode()) > 65536: raise Invalid('size/type')
        x = json.loads(raw, object_pairs_hook=unique, parse_constant=lambda _: (_ for _ in ()).throw(Invalid('nonfinite')))
        if type(x) is not dict or x.get('contract_version') != SV: raise Invalid('version')
        if type(x.get('gate_boot_id')) is not str or not HEX32.fullmatch(x['gate_boot_id']): raise Invalid('gate boot')
        uint(x.get('status_seq'), 1); uint(x.get('fault_epoch')); uint(x.get('fault_epoch_pending')); uint(x.get('published_mono_ns'))
        if type(x.get('host_boot_id')) is not str or not HEX32.fullmatch(x['host_boot_id']): raise Invalid('host')
        if x.get('state') not in ('NORMAL', 'FAULT'): raise Invalid('state')
        if type(x.get('fault_latched')) is not bool or type(x.get('cmd_blocked')) is not bool: raise Invalid('bool')
        n = x.get('nav_evidence')
        if type(n) is not dict or set(n) != {'scope_version', 'all_idle_proven', 'active_uuids'}: raise Invalid('nav evidence')
        if type(n['scope_version']) is not int or n['scope_version'] != 1 or type(n['all_idle_proven']) is not bool: raise Invalid('nav type')
        if type(n['active_uuids']) is not list or len(n['active_uuids']) > 256 or any(type(v) is not str or not HEX32.fullmatch(v) for v in n['active_uuids']): raise Invalid('uuids')
        extra = set(x) - {'contract_version', 'gate_boot_id', 'status_seq', 'fault_epoch', 'fault_epoch_pending', 'published_mono_ns', 'host_boot_id', 'state',
                          'fault_latched', 'cmd_blocked', 'nav_evidence'}
        if extra: raise Invalid('unknown field')
        return x
    except (ValueError, TypeError, UnicodeError, RecursionError) as exc:
        raise Invalid(str(exc)) from exc


def physical_output_blocked(gate_status):
    """machine D (Gate side, stated for completeness): the Gate zeroes its output unless it is itself NORMAL and unblocked.
    No receiver decision can relax this; the receiver only ever ADDS cancellation / refusal."""
    return not (isinstance(gate_status, dict) and gate_status.get('state') == 'NORMAL' and gate_status.get('cmd_blocked') is False and gate_status.get('fault_latched') is False)


def _validate_snapshot(s):
    """strict schema check of a restored snapshot; any deviation -> None (fail-closed, never raise)"""
    try:
        if type(s) is not dict or s.get('schema') != SNAPV: return None
        if set(s) != {'schema', 'high', 'accepted_boot', 'retired', 'bound_gid', 'alarm', 'goals', 'commands', 'nonces_used'}: return None
        if type(s['high']) is not dict or any(not HEX32.fullmatch(str(k)) or type(v) is not int or not 1 <= v <= MAX_U64 for k, v in s['high'].items()): return None
        if s['accepted_boot'] is not None and (type(s['accepted_boot']) is not str or not HEX32.fullmatch(s['accepted_boot'])): return None
        if type(s['retired']) is not list or any(type(b) is not str or not HEX32.fullmatch(b) for b in s['retired']): return None
        if type(s['bound_gid']) is not dict or any(type(k) is not str or type(v) is not str for k, v in s['bound_gid'].items()): return None
        if s['alarm'] is not None and type(s['alarm']) is not str: return None
        if type(s['goals']) is not dict: return None
        for u, g in s['goals'].items():
            if not HEX32.fullmatch(str(u)) or type(g) is not dict or g.get('state') not in LIVE + DONE + ('RECONCILIATION_REQUIRED',): return None
            if type(g.get('command_id')) is not str or not isinstance(g.get('admission'), dict): return None
        if type(s['commands']) is not dict or any(type(v) is not dict or set(v) != {'identity', 'uuid'} for v in s['commands'].values()): return None
        if type(s['nonces_used']) is not list or any(type(n) is not str for n in s['nonces_used']): return None
        return s
    except Exception:
        return None


class Model:
    def __init__(s, host_boot, agent_boot, key_registry, *, require_gate_attestation=True, restored=None, snapshot_required=False):
        s.lock = threading.RLock(); s.host = host_boot; s.agent_boot = agent_boot
        s.keys = dict(key_registry)                     # trusted config; there is no API to add keys
        s.req_att = require_gate_attestation
        s.corrupt = False; s.high = {}; s.accepted_boot = None; s.retired = set(); s.bound = {}; s.alarm = None
        s.goals = {}; s.commands = {}; s.nonces = {}; s.nonces_used = set()
        if restored is None and snapshot_required: s.corrupt = True; s.alarm = 'SNAPSHOT_MISSING'          # a restart must find its journal/snapshot
        if restored is not None:
            v = _validate_snapshot(restored)
            if v is None: s.corrupt = True; s.alarm = 'SNAPSHOT_CORRUPT'
            else:
                s.high = dict(v['high']); s.accepted_boot = v['accepted_boot']; s.retired = set(v['retired']); s.bound = dict(v['bound_gid']); s.alarm = v['alarm']
                s.goals = {u: dict(g) for u, g in v['goals'].items()}; s.commands = {c: dict(x) for c, x in v['commands'].items()}; s.nonces_used = set(v['nonces_used'])
                for g in s.goals.values():                  # a restart forgets whether a SENT goal was answered: outcome unknown until verified
                    if g['state'] in ('RESERVED', 'JOURNALED'): g['state'] = 'WITHDRAWN'          # never sent by this process: the send needs a live fence
                    elif g['state'] in SENT_LIKE: g['state'] = 'RECONCILIATION_REQUIRED'
        s.last = None; s.rx_ns = None; s.last_any_valid_ns = None; s.session = None; s.reconciling = s.accepted_boot is None; s.pending_boot = None; s.om_ok_for = None

    # ------------------------------------------------------------------ persistence
    def snapshot(s):
        with s.lock:
            return dict(schema=SNAPV, high=dict(s.high), accepted_boot=s.accepted_boot, retired=sorted(s.retired), bound_gid=dict(s.bound), alarm=s.alarm,
                        goals={u: dict(g) for u, g in s.goals.items()}, commands={c: dict(x) for c, x in s.commands.items()}, nonces_used=sorted(s.nonces_used))

    # ------------------------------------------------------------------ status intake
    def challenge(s, nonce, now_ns):
        with s.lock:
            if type(nonce) is str and HEX32.fullmatch(nonce) and nonce not in s.nonces_used: s.nonces[nonce] = now_ns

    def receive(s, raw, now_ns, *, writers, same_host_namespace=True, verified_publisher=True):
        """one status message. An invalid single message is DROPPED (no state change): it neither grants nor, by itself, cancels."""
        with s.lock:
            if s.corrupt: return False
            try:
                uint(now_ns); x = parse(raw)
                if verified_publisher is not True: raise Invalid('publisher not authenticated')
                if type(writers) not in (list, tuple) or len(writers) != 1 or type(writers[0]) is not str: raise Invalid('writers')
                if same_host_namespace is not True or x['host_boot_id'] != s.host: raise Invalid('clock domain')
                if not 0 <= now_ns - x['published_mono_ns'] <= SRC_AGE_NS: raise Invalid('freshness')
                b = x['gate_boot_id']
                if b in s.bound and s.bound[b] != writers[0]: s.alarm = s.alarm or 'GID_CHANGED_WITHIN_BOOT'; raise Invalid('gid')
                if x['status_seq'] <= s.high.get(b, 0): raise Invalid('sequence')
            except Invalid:
                return False
            s.bound.setdefault(b, writers[0]); s.high[b] = x['status_seq']
            if b in s.retired: s.alarm = s.alarm or 'RETIRED_BOOT_ALIVE'; return False
            if s.accepted_boot is not None and b != s.accepted_boot:
                if s.pending_boot != b: s.reconciling = True; s.pending_boot = b; s.session = None; s.om_ok_for = None
            elif s.accepted_boot is None: s.pending_boot = b
            if s.last is not None and safety_digest(s.last) != safety_digest(x): s.session = None if (s.session and s.session['safety_digest'] != safety_digest(x)) else s.session
            s.last = x; s.rx_ns = now_ns; s.last_any_valid_ns = now_ns; s._try_accept_boot(); return True

    # ------------------------------------------------------------------ attestations (Gate status signature; OM decision)
    def _verify_sig(s, rec, role, now_ns):
        k = s.keys.get(rec.get('key_id'))
        if k is None: return False
        krole, pub, not_after = k
        if krole != role or now_ns > not_after: return False
        try: pub.verify(base64.b64decode(rec['sig']), canon({kk: vv for kk, vv in rec.items() if kk != 'sig'})); return True
        except Exception: return False

    def verify_gate_attestation(s, rec, now_ns):
        """Gate-signed statement over the CURRENT status body (status_digest + safety_digest) and this Agent's fresh challenge nonce."""
        with s.lock:
            try:
                if s.corrupt or s.last is None or type(rec) is not dict: return False
                if set(rec) != {'contract_version', 'kind', 'key_id', 'gate_boot_id', 'status_seq', 'status_digest', 'safety_digest', 'fault_epoch', 'nonce', 'agent_boot_id', 'sig'}: return False
                if rec['contract_version'] != AV or rec['kind'] != 'GATE_STATUS': return False
                if not s._verify_sig(rec, 'GATE', now_ns): return False
                x = s.last
                if (rec['gate_boot_id'], rec['status_seq'], rec['status_digest'], rec['safety_digest'], rec['fault_epoch']) != (x['gate_boot_id'], x['status_seq'], status_digest(x), safety_digest(x), x['fault_epoch']): return False
                if rec['agent_boot_id'] != s.agent_boot: return False
                n = rec['nonce']
                if n in s.nonces_used or n not in s.nonces or not 0 <= now_ns - s.nonces[n] <= NONCE_TTL_NS: return False
                s.nonces_used.add(n); s.nonces.pop(n, None)
                s.session = dict(gate_boot_id=x['gate_boot_id'], safety_digest=safety_digest(x), until_ns=s.nonces_issue_until(now_ns)); return True
            except Exception:
                return False

    def nonces_issue_until(s, now_ns): return now_ns + NONCE_TTL_NS

    def verify_om_record(s, rec, now_ns):
        """OM decision ACCEPT_GATE_GENERATION for the pending boot (never replaces Gate observation: acceptance also needs evidence)."""
        with s.lock:
            try:
                if s.corrupt or type(rec) is not dict or set(rec) != {'contract_version', 'kind', 'key_id', 'gate_boot_id', 'safety_digest', 'nonce', 'agent_boot_id', 'om_generation', 'sig'}: return False
                if rec['contract_version'] != AV or rec['kind'] != 'ACCEPT_GATE_GENERATION' or not s._verify_sig(rec, 'OPERATION_MANAGER', now_ns): return False
                if s.last is None or rec['gate_boot_id'] != s.pending_boot or rec['safety_digest'] != safety_digest(s.last) or rec['agent_boot_id'] != s.agent_boot: return False
                n = rec['nonce']
                if n in s.nonces_used or n not in s.nonces or not 0 <= now_ns - s.nonces[n] <= NONCE_TTL_NS: return False
                s.nonces_used.add(n); s.nonces.pop(n, None); s.om_ok_for = rec['gate_boot_id']; s._try_accept_boot(); return True
            except Exception:
                return False

    def _try_accept_boot(s):
        if not s.reconciling or s.last is None or s.alarm: return
        b = s.last['gate_boot_id']
        if b != s.pending_boot or not s.last['nav_evidence']['all_idle_proven'] or s.last['nav_evidence']['active_uuids']: return
        if any(g['state'] not in DONE for g in s.goals.values()): return
        if s.accepted_boot is not None and s.om_ok_for != b: return            # a generation CHANGE needs an authorised decision (no automatic re-arm)
        if s.accepted_boot is not None: s.retired.add(s.accepted_boot)
        s.accepted_boot = b; s.reconciling = False

    # ------------------------------------------------------------------ machine A: admission
    def admission_reasons(s, now_ns, *, verified_nav_observation):
        with s.lock:
            r = []
            if s.corrupt: r.append('SNAPSHOT_CORRUPT')
            if s.alarm: r.append('ALARM:' + s.alarm)
            if s.last is None: r.append('NO_VALID_STATUS'); return r
            x = s.last
            if type(now_ns) is not int or not 0 <= now_ns - s.rx_ns <= RX_AGE_NS: r.append('RX_AGE')
            if type(now_ns) is not int or not 0 <= now_ns - x['published_mono_ns'] <= SRC_AGE_NS: r.append('SOURCE_AGE')
            if s.reconciling or x['gate_boot_id'] != s.accepted_boot: r.append('BOOT_NOT_ACCEPTED')
            if x['state'] != 'NORMAL' or x['fault_latched'] or x['cmd_blocked']: r.append('GATE_NOT_NORMAL')
            if x['fault_epoch_pending'] != 0: r.append('EPOCH_PENDING')
            if not x['nav_evidence']['all_idle_proven'] or x['nav_evidence']['active_uuids']: r.append('NAV_NOT_IDLE')
            if verified_nav_observation is not True: r.append('NAV_OBSERVATION_UNVERIFIED')
            if s.req_att and not (s.session and s.session['gate_boot_id'] == x['gate_boot_id'] and s.session['safety_digest'] == safety_digest(x) and now_ns <= s.session['until_ns']):
                r.append('NO_GATE_ATTESTATION')
            if any(g['state'] not in DONE for g in s.goals.values()): r.append('OWNED_GOAL_NOT_FINISHED')
            return r

    def admitted(s, now_ns, *, verified_nav_observation):
        return not s.admission_reasons(now_ns, verified_nav_observation=verified_nav_observation)

    def reserve(s, command_id, identity, now_ns, uuid_hex, *, verified_nav_observation):
        """intent reservation = admission + single in-flight goal + command-id idempotence, under one lock.
        Returns the reserved UUID (existing one for an identical duplicate command) or None."""
        with s.lock:
            if type(command_id) is not str or not command_id or type(identity) is not str or type(uuid_hex) is not str or not HEX32.fullmatch(uuid_hex): return None
            prev = s.commands.get(command_id)
            if prev is not None:
                if prev['identity'] != identity: s.alarm = s.alarm or 'COMMAND_IDENTITY_CONFLICT'; return None
                return prev['uuid']                                                  # duplicate delivery: same reservation, never a second goal
            if uuid_hex in s.goals: return None
            if s.admission_reasons(now_ns, verified_nav_observation=verified_nav_observation): return None
            x = s.last
            s.goals[uuid_hex] = dict(state='RESERVED', command_id=command_id, admission=dict(gate_boot_id=x['gate_boot_id'], fault_epoch=x['fault_epoch'], status_seq=x['status_seq']))
            s.commands[command_id] = dict(identity=identity, uuid=uuid_hex); return uuid_hex

    def journal_saved(s, uuid_hex, ok=True):
        with s.lock:
            g = s.goals.get(uuid_hex)
            if g is None or g['state'] != 'RESERVED': return False
            g['state'] = 'JOURNALED' if ok else 'WITHDRAWN'; return ok

    def may_send(s, uuid_hex, now_ns, *, verified_nav_observation):
        """final fence immediately before send_goal_async(goal_uuid=uuid): re-checks admission incl. SOURCE age; withdraws on failure"""
        with s.lock:
            g = s.goals.get(uuid_hex)
            if g is None or g['state'] != 'JOURNALED': return False
            others = [u for u, o in s.goals.items() if u != uuid_hex and o['state'] not in DONE]
            r = [x for x in s.admission_reasons(now_ns, verified_nav_observation=verified_nav_observation) if x != 'OWNED_GOAL_NOT_FINISHED']
            if others or r or s._generation_changed(g): g['state'] = 'WITHDRAWN'; return False
            g['state'] = 'SENT'; return True

    # ------------------------------------------------------------------ machine C: goal lifecycle
    def goal_response(s, uuid_hex, outcome):
        with s.lock:
            g = s.goals.get(uuid_hex)
            if g is None or g['state'] not in ('SENT', 'CANCEL_REQUESTED', 'CANCEL_ACKED'): return False
            if outcome == 'REJECTED' and g['state'] == 'SENT': g['state'] = 'REJECTED'
            elif outcome == 'ACCEPTED' and g['state'] == 'SENT': g['state'] = 'ACCEPTED'
            elif outcome == 'LOST' and g['state'] == 'SENT': g['state'] = 'RESPONSE_UNKNOWN'
            return True                                       # a late acceptance after a cancel request keeps the cancel path

    def cancel_requested(s, uuid_hex):
        with s.lock:
            g = s.goals.get(uuid_hex)
            if g is None or g['state'] not in ('SENT', 'ACCEPTED', 'RESPONSE_UNKNOWN'): return False
            g['state'] = 'CANCEL_REQUESTED'; return True

    def cancel_ack(s, uuid_hex):
        with s.lock:
            g = s.goals.get(uuid_hex)
            if g is None or g['state'] != 'CANCEL_REQUESTED': return False
            g['state'] = 'CANCEL_ACKED'; return True        # acknowledgement is NOT terminal

    def terminal(s, uuid_hex, *, verified_terminal):
        with s.lock:
            g = s.goals.get(uuid_hex)
            if g is None or verified_terminal is not True or g['state'] in DONE: return False
            g['state'] = 'TERMINAL'; s._try_accept_boot(); return True

    def terminal_lost(s, uuid_hex):
        with s.lock:
            g = s.goals.get(uuid_hex)
            if g is None or g['state'] in DONE: return False
            g['state'] = 'RECONCILIATION_REQUIRED'; return True

    # ------------------------------------------------------------------ machine B: cancel
    def _generation_changed(s, g):
        x = s.last
        return x is None or (x['gate_boot_id'], x['fault_epoch']) != (g['admission']['gate_boot_id'], g['admission']['fault_epoch'])

    def cancel_reasons(s, now_ns):
        """safety-evidence loss, fault, pending persistence or generation change. An attestation expiring or a healthy heartbeat is NOT a reason."""
        with s.lock:
            r = []
            if s.corrupt: r.append('SNAPSHOT_CORRUPT')
            if s.alarm: r.append('ALARM')
            if s.last_any_valid_ns is None or type(now_ns) is not int or now_ns - s.last_any_valid_ns > LOSS_NS: r.append('EVIDENCE_LOST')
            if s.last is not None:
                x = s.last
                if x['state'] != 'NORMAL' or x['fault_latched'] or x['cmd_blocked']: r.append('GATE_FAULT')
                if x['fault_epoch_pending'] != 0: r.append('EPOCH_PENDING')
                if s.reconciling: r.append('BOOT_CHANGED')
            return r

    def cancel_targets(s, now_ns):
        with s.lock:
            common = s.cancel_reasons(now_ns); out = []
            for u, g in s.goals.items():
                if g['state'] not in ('SENT', 'ACCEPTED', 'RESPONSE_UNKNOWN', 'RECONCILIATION_REQUIRED', 'CANCEL_REQUESTED'): continue
                if common or s._generation_changed(g) or g['state'] == 'RECONCILIATION_REQUIRED': out.append(u)
            return sorted(out)

    def withdraw_unsent_on_fault(s, now_ns):
        """RESERVED/JOURNALED reservations never reached Nav2: on any cancel reason they are withdrawn locally (nothing to cancel remotely)"""
        with s.lock:
            if not s.cancel_reasons(now_ns): return []
            w = [u for u, g in s.goals.items() if g['state'] in ('RESERVED', 'JOURNALED')]
            for u in w: s.goals[u]['state'] = 'WITHDRAWN'
            return w
