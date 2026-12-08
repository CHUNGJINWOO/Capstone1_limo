"""2차 재시작 때 승인이 있는 상태의 무효화 시험(i1r_repeat_armed, i1r_repeat_armed_active) 추가 diff를 만든다(원본은 읽기만).
인자: <C9w4 사본> <패치 출력>"""
import difflib
import sys
from pathlib import Path

base, out = Path(sys.argv[1]), Path(sys.argv[2])


def patched(rel, pairs):
    old = (base / rel).read_text()
    new = old
    for a, b in pairs:
        assert new.count(a) == 1, (rel, a)
        new = new.replace(a, b)
    return difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/' + rel, 'b/' + rel)


NEW = '''def edge_binder(d):
    return (d.edge or {}).get('binder') or {}


def edge_view(d):
    b = edge_binder(d)
    return {k: b.get(k, 'ABSENT') for k in ('state', 'binder_state', 'binder_reason', 'edge_approved', 'active_authorization_id')}


def edge_approval_gone(d, n):
    """Edge의 주행 승인이 없다는 것을 **관측**한다(필드가 없거나 아직 보고가 없으면 통과가 아니다)."""
    def gone():
        b = edge_binder(d)
        return b.get('edge_approved') is False and 'active_authorization_id' in b and b['active_authorization_id'] is None
    d.check('reg_edge_approval_gone_%d' % n, bool(d.until(gone, 10)), edge_view(d))


def arm_after_restart(d, out, f, lease):
    """재시작 뒤의 새 승인만 한다(임무 없음): 새 Lease → arm(래치면 LIMO 운영자 로컬 해제 1회) → 승인만으로 이동 없음. 성공하면 Lease."""
    lease = i1.lease_of(f, lease)
    ta = time.time()
    st, ra = f.op('arm', lease, timeout=20)
    if ra.get('status') != 'SUCCEEDED':
        dg.note('rearm.arm_before_local_reset', (st, ra.get('status'), str(ra.get('detail'))[:160]))
        d.ctl('local_reset')
        d.spin(6.0)
        d.check('reg_rearm_local_reset_alone_no_motion', not d.nonzero(since=ta) and not d.gate.get('armed'), len(d.nonzero(since=ta)))
        st, ra = f.op('arm', lease, timeout=20)
    d.spin(3.0)
    ok = d.check('reg_rearm_before_second_restart', ra.get('status') == 'SUCCEEDED' and d.gate.get('armed') is True and bool(d.gate.get('arm_id')),
                 (st, ra, d.gate.get('arm_id'), d.gate.get('block_reasons')))
    d.check('reg_rearm_alone_no_motion', not d.nonzero(since=ta), len(d.nonzero(since=ta)))
    return lease if ok else None


def first_restart_then_rearm(d, out, f, lease, key):
    """완료된 임무 → 1차 재시작·해제 확인 → 새 승인. 성공하면 (옛 임무, Lease)."""
    mid = completed_goal(d, out, f, lease, key)
    if not mid:
        return None
    r = restart(d, out, 1)
    if not r:
        return None
    t, old_arm, pre = r
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 1)
    if not released_with_new_evidence(d, out, 1, t, pre):
        return None
    release_does_not_move(d, out, 1)
    lease = arm_after_restart(d, out, f, lease)
    return (mid, lease) if lease else None


def run_repeat_armed(d, out, f, lease):
    """첫 재시작 뒤 새 운영자 승인(arm)이 **있고 목표는 없는** 상태에서 두 번째 재시작: 승인이 게이트에서 사라지고, 다시 승인하기 전에는 움직이지 않는다.
    이 상태의 Edge에는 주행 승인이 원래 없으므로 Edge 주행 승인의 무효화는 repeat_armed_active가 본다."""
    first = first_restart_then_rearm(d, out, f, lease, 'reg-rarmed')
    if not first:
        return
    mid, lease = first
    armed_id = d.gate.get('arm_id')
    dg.note('restart2.edge_before', edge_view(d))
    r = restart(d, out, 2)
    if not r:
        return
    t, old_arm, pre = r
    if not d.check('reg_pre_second_restart_armed', bool(old_arm) and old_arm == armed_id, (old_arm, armed_id)):
        return
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 2)
    edge_approval_gone(d, 2)
    if not released_with_new_evidence(d, out, 2, t, pre):
        return
    release_does_not_move(d, out, 2)
    d.check('reg_old_mission_unchanged', f.status(mid).get('status') == 'SUCCEEDED', f.status(mid).get('status'))
    new_approval_moves(d, out, f, lease)


def run_repeat_armed_active(d, out, f, lease):
    """첫 재시작 뒤 새 승인으로 **이동 중**(게이트 arm과 Edge 주행 승인이 모두 활성)일 때 두 번째 재시작:
    정지, 두 승인의 무효화, 자동 재개 없음, 결과를 모르는 임무의 새 임무 차단을 본다."""
    first = first_restart_then_rearm(d, out, f, lease, 'reg-rarmed-active')
    if not first:
        return
    _, lease = first
    armed_id = d.gate.get('arm_id')
    mid = _active_pre(d, out, f, lease, 'reg-rarmed-move')
    if not mid:
        return
    rid = (d.gate.get('active') or {}).get('request_id')

    def approved():
        b = edge_binder(d)
        return b.get('edge_approved') is True and bool(b.get('active_authorization_id'))
    d.until(approved, 10)
    pre = dg.wd_last(out)
    if not d.check('reg_pre_second_restart_active_approval',
                   approved() and d.gate.get('state') == 'ACTIVE' and d.gate.get('arm_id') == armed_id and pre.get('nav_active') == 1
                   and not set(dg.results_of(d, rid)) & set(dg.TERMINAL),
                   {'edge': edge_view(d), 'gate': d.gate.get('state'), 'wd': dg.wd_view(pre)}):
        return
    r = restart(d, out, 2)
    if not r:
        return
    t, old_arm, pre = r
    if not d.check('reg_pre_second_restart_armed', bool(old_arm) and old_arm == armed_id, (old_arm, armed_id)):
        return
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 2)
    edge_approval_gone(d, 2)
    if not released_with_new_evidence(d, out, 2, t, pre):
        return
    release_does_not_move(d, out, 2)
    unknown_stays_blocked(d, out, f, lease, mid, t)


RUNNERS = {'idle': run_idle, 'active': run_active, 'cancel': run_cancel, 'proof_fail': run_proof_fail, 'repeat': run_repeat,
           'repeat_armed': run_repeat_armed, 'repeat_armed_active': run_repeat_armed_active}
'''

chunks = list(patched('tests/vnet/i1r_scenario.py', [
    ("RUNNERS = {'idle': run_idle, 'active': run_active, 'cancel': run_cancel, 'proof_fail': run_proof_fail, 'repeat': run_repeat}\n", NEW),
]))
chunks += list(patched('analysis/reg_vrun.sh', [
    ('case "$sc" in i1r_idle|i1r_active|i1r_cancel|i1r_proof_fail|i1r_repeat|recover) ;;',
     'case "$sc" in i1r_idle|i1r_active|i1r_cancel|i1r_proof_fail|i1r_repeat|i1r_repeat_armed|i1r_repeat_armed_active|recover) ;;'),
]))
with open(out, 'x') as f:
    f.write(''.join(chunks))
print('ok')
