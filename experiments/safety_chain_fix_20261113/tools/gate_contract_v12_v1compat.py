"""gate_contract_v12_v1compat.py - meaning check of the 32 v1 vectors (docs/GATE_STATE_CONTRACT_V1_VECTORS_20261116.json) under the v1.2 model.
Each v1 status sequence is replayed in two modes:
  evidence_only : v1.2 evidence rules, Gate attestation NOT required, an OM generation decision injected as a premise when a new boot appears
                  (v1 accepted a new boot automatically; v1.2 requires an authorised decision)
  strict        : v1.2 as proposed (Gate attestation required; none supplied in v1 vectors)
Classification: COMPATIBLE (evidence_only == v1 expectations) / CHANGED_SEMANTICS (evidence_only differs: reason recorded) /
SUPERSEDED (uses v1-only events: v1 attestation record, cross-host echo path, stored command context -> covered by named v1.2 tests).
In strict mode every v1 'permit' becomes 'deny' by design (attestation is mandatory) - reported as a count, not as a failure.
usage: python3 -I tools/gate_contract_v12_v1compat.py <vectors.json> <out.json>"""
import json, os, sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gate_contract_v12_model as v

HOSTX = 'a' * 32; OTHER = 'c' * 32
SUPERSEDED = {'V24': 'cross-host freshness via challenge echo is not in the v1.2 model (same-clock-domain only); kept as contract text, test pending',
              'V25': 'same as V24 (expired echo)', 'V26': 'v1 OM record format replaced -> R13', 'V27': 'replaced -> A10', 'V28': 'replaced -> A09', 'V29': 'replaced -> A09',
              'V30': 'replaced -> R16', 'V31': 'stored command context replaced by reservation generation fence -> A04/R11'}


def conv(m, v1host):
    if not isinstance(m, dict) or m.get('contract_version') != 'gate-status/1': return json.dumps(dict(m, contract_version='gate-status/legacy-or-unknown'))
    st = 'NORMAL' if m['state'] == 'NORMAL' else 'FAULT'
    d = dict(contract_version=v.SV, gate_boot_id=m['gate_boot_id'], status_seq=m['status_seq'], fault_epoch=m['fault_epoch'], fault_epoch_pending=m['fault_epoch_pending'],
             published_mono_ns=m.get('published_mono_ns'), host_boot_id=HOSTX if m.get('host_boot_id') == v1host else OTHER, state=st,
             fault_latched=m['fault_latched'], cmd_blocked=m['cmd_blocked'], nav_evidence=dict(scope_version=1, all_idle_proven=m['nav_evidence']['all_idle_proven'],
             active_uuids=['%032x' % (abs(hash(u)) % (1 << 120)) for u in m['nav_evidence']['active_uuids']]))
    return json.dumps(d)


def snap(p):
    if p is None: return None
    goals = {('%032x' % (i + 1)): dict(state={'ACTIVE': 'ACCEPTED', 'TERMINAL': 'TERMINAL'}.get(st, 'ACCEPTED'), command_id='v1-' + u, admission=dict(gate_boot_id=p.get('accepted_boot'), fault_epoch=0, status_seq=1))
             for i, (u, st) in enumerate(sorted((p.get('owned') or {}).items()))}
    return dict(schema=v.SNAPV, high={}, accepted_boot=p.get('accepted_boot'), retired=list(p.get('retired', [])), bound_gid={}, alarm=None, goals=goals,
                commands={g['command_id']: dict(identity='v1', uuid=u) for u, g in goals.items()}, nonces_used=[])


def replay(vec, v1host, strict):
    m = v.Model(HOSTX, 'agent-boot-1', {}, require_gate_attestation=strict, restored=snap(vec['persisted']))
    if vec['persisted'] is not None:                  # v1 restored goals were still live: model them as live (not 'restart-unknown') to keep v1 meaning
        for u, g in m.goals.items():
            if g['state'] == 'RECONCILIATION_REQUIRED': g['state'] = 'ACCEPTED'
    goal_ids = {}; out = []
    for e in vec['events']:
        t = int(round(e['t'] * 1e9))
        if e['type'] == 'status':
            m.receive(conv(e['msg'], v1host), t, writers=e['writers'])
            if not strict and m.reconciling and m.accepted_boot is not None and m.last is not None:
                m.om_ok_for = m.pending_boot; m._try_accept_boot()            # premise: authorised OM decision exists
        elif e['type'] == 'goal':
            u = goal_ids.setdefault(e['uuid'], '%032x' % (100 + len(goal_ids)))
            if e['state'] == 'ACTIVE':
                x = m.last; m.goals[u] = dict(state='ACCEPTED', command_id='v1-' + e['uuid'], admission=dict(gate_boot_id=x['gate_boot_id'], fault_epoch=x['fault_epoch'], status_seq=x['status_seq']))
            elif e['state'] == 'TERMINAL': m.terminal(u, verified_terminal=True)
            elif e['state'] == 'CANCEL_ACK': m.goals[u]['state'] = 'CANCEL_ACKED'
        elif e['type'] == 'decide':
            p = m.admitted(t, verified_nav_observation=True); c = bool(m.cancel_targets(t))
            out.append(dict(t=e['t'], v1_permit=e['expect_permit'], v12_permit=p, v1_cancel=e['expect_cancel'], v12_cancel=c, reasons=m.admission_reasons(t, verified_nav_observation=True)))
    return out


def main():
    V = json.load(open(sys.argv[1])); res = []
    for vec in V['vectors']:
        if vec['id'] in SUPERSEDED: res.append(dict(id=vec['id'], title=vec['title'], verdict='SUPERSEDED', note=SUPERSEDED[vec['id']])); continue
        ev = replay(vec, V['receiver_host_boot_id'], False); stv = replay(vec, V['receiver_host_boot_id'], True)
        same = all(d['v1_permit'] == d['v12_permit'] and (d['v1_cancel'] is None or d['v1_cancel'] == d['v12_cancel']) for d in ev)
        strict_flips = sum(1 for d in stv if d['v1_permit'] and not d['v12_permit'])
        res.append(dict(id=vec['id'], title=vec['title'], verdict='COMPATIBLE' if same else 'CHANGED_SEMANTICS', evidence_only=ev, strict_permit_to_deny=strict_flips,
                        strict_any_permit=any(d['v12_permit'] for d in stv)))
    json.dump(dict(note='v1 vectors replayed under the v1.2 design model; synthetic', results=res), open(sys.argv[2], 'w'), indent=1)
    for r in res: print(f"{r['verdict']:18s} {r['id']:5s} strict_flips={r.get('strict_permit_to_deny', '-')} strict_any_permit={r.get('strict_any_permit', '-')} {r['title'][:70]}")
    from collections import Counter; print(dict(Counter(r['verdict'] for r in res)))
    for r in res:
        if r['verdict'] == 'CHANGED_SEMANTICS': print('  CHANGED', r['id'], [(d['t'], d['v1_permit'], d['v12_permit'], d['v1_cancel'], d['v12_cancel'], d['reasons']) for d in r['evidence_only']])


if __name__ == '__main__':
    main()
