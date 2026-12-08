#!/usr/bin/env python3
"""attestation_contract_reference.py - REFERENCE validator for the PROPOSED Gate reconciliation attestation (contract draft v0, 2026-11-15).
Not used by any Gate / Agent / Server. It makes the proposed rules executable and checks them against fixed cases (offline, no ROS).
Generation = (gate_boot_id, fault_epoch). An attestation may only REPLACE MISSING Nav2 evidence (Gate state UNKNOWN or fault goals whose end the Gate
cannot observe); it can never override what the Gate itself observes (a goal still active in the Gate's latest status sample stays blocking).
Authentication: HMAC-SHA256 over the canonical JSON (sorted keys, no 'mac') with a per-role key provisioned outside the repository (test keys below).
usage: python3 tools/attestation_contract_reference.py <out.json>"""
import hashlib, hmac, json, sys

TERMINAL = {'SUCCEEDED', 'CANCELED', 'ABORTED'}
EVIDENCE_OK = {'RESULT_RESPONSE', 'STATUS_TERMINAL', 'CANCEL_RESPONSE_TERMINATED'}     # observed by the attester for THAT uuid
OM_BASIS = {'NAV2_INCARNATION_AFTER_GATE_BOOT_AND_OPERATOR_CHECK', 'OPERATOR_PHYSICAL_CHECK_AND_NAV2_RESTART'}
MAX_TTL_S = 5.0


def canon(d): return json.dumps({k: v for k, v in d.items() if k != 'mac'}, sort_keys=True, separators=(',', ':')).encode()
def sign(d, key): return dict(d, mac=hmac.new(key, canon(d), hashlib.sha256).hexdigest())


def validate(att, gate, keys):
    """att: attestation dict. gate: the Gate's own view {boot_id, fault_epoch, challenge, challenge_issued_mono, now_mono, state, nav_evidence,
    status_writer_gids, active_uuids_last_sample (None = never observed), fault_goals, action_servers, used_challenges}. -> (accepted, reason)"""
    if att.get('contract_version') != 0: return False, 'BAD_VERSION'
    role = att.get('role')
    if role not in keys: return False, 'UNKNOWN_ROLE'
    if not hmac.compare_digest(str(att.get('mac', '')), hmac.new(keys[role], canon(att), hashlib.sha256).hexdigest()): return False, 'BAD_MAC'
    if att.get('gate_boot_id') != gate['boot_id'] or att.get('fault_epoch') != gate['fault_epoch']: return False, 'GENERATION_MISMATCH'
    if att.get('challenge') != gate['challenge'] or att['challenge'] in gate['used_challenges']: return False, 'CHALLENGE_MISMATCH_OR_REPLAY'
    if gate['now_mono'] - gate['challenge_issued_mono'] > MAX_TTL_S: return False, 'CHALLENGE_EXPIRED'
    if gate['state'] != 'INITIALIZING': return False, 'GATE_NOT_INITIALIZING'
    if sorted(att.get('status_writer_gids', [])) != sorted(gate['status_writer_gids']): return False, 'NAV2_INCARNATION_MISMATCH'
    if sorted(att.get('action_servers', [])) != sorted(gate['action_servers']): return False, 'SCOPE_INCOMPLETE'
    owned = {g['uuid']: g for g in att.get('owned_goals', [])}; ext = {g['uuid']: g for g in att.get('external_goals', [])}
    for g in list(owned.values()) + list(ext.values()):
        if g.get('terminal_status') not in TERMINAL or g.get('evidence') not in EVIDENCE_OK: return False, f"UUID_NOT_PROVEN_TERMINAL:{g.get('uuid')}"
    if role == 'AGENT' and ext: return False, 'AGENT_CANNOT_ATTEST_EXTERNAL_GOALS'
    act = gate['active_uuids_last_sample']
    if act is not None:
        still = set(act) & (set(owned) | set(ext))
        if still: return False, f'GATE_OBSERVES_ACTIVE:{sorted(still)[0]}'                  # status beats attestation
        uncovered = set(act) - set(owned) - set(ext)
        if uncovered: return False, f'ACTIVE_UUID_NOT_COVERED:{sorted(uncovered)[0]}'
    fg = set(gate['fault_goals'])
    if fg - set(owned) - set(ext): return False, f'FAULT_GOAL_NOT_COVERED:{sorted(fg - set(owned) - set(ext))[0]}'
    if act is None:                                                                     # the Gate never saw a status sample: unknown goals cannot be excluded by the Agent
        if role != 'OPERATION_MANAGER': return False, 'NO_STATUS_SAMPLE_REQUIRES_OPERATION_MANAGER'
        if att.get('no_unknown_goals_basis') not in OM_BASIS: return False, 'OM_BASIS_MISSING'
    return True, 'ACCEPTED'


def main():
    K = {'AGENT': b'test-agent-key', 'OPERATION_MANAGER': b'test-om-key'}
    G0 = dict(boot_id='gb1', fault_epoch=4, challenge='c1', challenge_issued_mono=100.0, now_mono=101.0, state='INITIALIZING', nav_evidence='UNKNOWN',
              status_writer_gids=['w1'], active_uuids_last_sample=None, fault_goals=[], action_servers=['navigate_to_pose'], used_challenges=[])
    A0 = dict(contract_version=0, gate_boot_id='gb1', fault_epoch=4, challenge='c1', status_writer_gids=['w1'], action_servers=['navigate_to_pose'], owned_goals=[], external_goals=[])
    def att(role='AGENT', **kw): return sign(dict(A0, role=role, **kw), K[role] if role in K else b'x')
    def g(**kw): return dict(G0, **kw)
    term = lambda u: dict(uuid=u, terminal_status='CANCELED', evidence='CANCEL_RESPONSE_TERMINATED')
    cases = [
        ('agent_alone_without_any_status_sample', att(), g(), False, 'NO_STATUS_SAMPLE_REQUIRES_OPERATION_MANAGER'),
        ('om_without_basis', att('OPERATION_MANAGER'), g(), False, 'OM_BASIS_MISSING'),
        ('om_fresh_nav2_basis', att('OPERATION_MANAGER', no_unknown_goals_basis='NAV2_INCARNATION_AFTER_GATE_BOOT_AND_OPERATOR_CHECK'), g(), True, 'ACCEPTED'),
        ('agent_owned_fault_goal_proven_terminal_status_seen', att(owned_goals=[term('u1')]), g(active_uuids_last_sample=[], fault_goals=['u1']), True, 'ACCEPTED'),
        ('status_still_shows_goal_active', att(owned_goals=[term('u1')]), g(active_uuids_last_sample=['u1'], fault_goals=['u1']), False, 'GATE_OBSERVES_ACTIVE:u1'),
        ('external_active_goal_agent_cannot_cover', att(owned_goals=[term('u1')]), g(active_uuids_last_sample=['x9'], fault_goals=['u1', 'x9']), False, 'ACTIVE_UUID_NOT_COVERED:x9'),
        ('agent_claims_external', att(external_goals=[term('x9')]), g(active_uuids_last_sample=[], fault_goals=['x9']), False, 'AGENT_CANNOT_ATTEST_EXTERNAL_GOALS'),
        ('om_covers_external_terminal', att('OPERATION_MANAGER', external_goals=[term('x9')]), g(active_uuids_last_sample=[], fault_goals=['x9']), True, 'ACCEPTED'),
        ('fault_goal_not_covered', att(), g(active_uuids_last_sample=[], fault_goals=['u1']), False, 'FAULT_GOAL_NOT_COVERED:u1'),
        ('not_proven_terminal', att(owned_goals=[dict(uuid='u1', terminal_status='CANCELED', evidence='ASSUMED')]), g(active_uuids_last_sample=[], fault_goals=['u1']), False, 'UUID_NOT_PROVEN_TERMINAL:u1'),
        ('old_gate_boot', att(gate_boot_id='gb0'), g(), False, 'GENERATION_MISMATCH'),
        ('old_fault_epoch', att(fault_epoch=3), g(), False, 'GENERATION_MISMATCH'),
        ('replayed_challenge', att(), g(used_challenges=['c1']), False, 'CHALLENGE_MISMATCH_OR_REPLAY'),
        ('expired_challenge', att(), g(now_mono=106.0), False, 'CHALLENGE_EXPIRED'),
        ('nav2_restarted_since_attester_looked', att(), g(status_writer_gids=['w2']), False, 'NAV2_INCARNATION_MISMATCH'),
        ('scope_missing_navigate_through_poses', att(), g(action_servers=['navigate_to_pose', 'navigate_through_poses']), False, 'SCOPE_INCOMPLETE'),
        ('tampered_after_signing', dict(att(owned_goals=[term('u1')]), owned_goals=[term('u1'), term('u2')]), g(active_uuids_last_sample=[], fault_goals=['u1']), False, 'BAD_MAC'),
        ('wrong_role_key', dict(att(), role='OPERATION_MANAGER'), g(), False, 'BAD_MAC'),
        ('gate_already_normal', att(owned_goals=[term('u1')]), g(state='NORMAL', active_uuids_last_sample=[], fault_goals=['u1']), False, 'GATE_NOT_INITIALIZING'),
    ]
    res = []
    for name, a, gv, exp_ok, exp_reason in cases:
        ok, why = validate(a, gv, K); res.append(dict(case=name, expected=[exp_ok, exp_reason], observed=[ok, why], verdict='PASS' if (ok, why) == (exp_ok, exp_reason) else 'FAIL'))
    json.dump(dict(note='reference validator for a PROPOSED contract; not part of any running component', results=res,
                   totals={v: sum(1 for r in res if r['verdict'] == v) for v in ('PASS', 'FAIL')}), open(sys.argv[1], 'w'), indent=1)
    for r in res: print(r['verdict'], r['case'], '' if r['verdict'] == 'PASS' else r)


if __name__ == '__main__':
    main()
