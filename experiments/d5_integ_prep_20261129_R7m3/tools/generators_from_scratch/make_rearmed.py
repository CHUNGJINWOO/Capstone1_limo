"""2차 재시작 때 승인이 있는 상태의 무효화 시험(i1r_repeat_armed) 추가 diff를 만든다(원본은 읽기만). 인자: <C9w4 사본> <패치 출력>"""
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


NEW = '''def arm_after_restart(d, out, f, lease):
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


def run_repeat_armed(d, out, f, lease):
    """첫 재시작 뒤 새 승인이 **있는** 상태에서 두 번째 재시작: 그 승인이 게이트와 Edge에서 사라지고, 다시 승인하기 전에는 움직이지 않는다."""
    mid = completed_goal(d, out, f, lease, 'reg-rarmed')
    if not mid:
        return
    r = restart(d, out, 1)
    if not r:
        return
    t, old_arm, pre = r
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 1)
    if not released_with_new_evidence(d, out, 1, t, pre):
        return
    release_does_not_move(d, out, 1)
    lease = arm_after_restart(d, out, f, lease)
    if not lease:
        return
    armed_id = d.gate.get('arm_id')
    r = restart(d, out, 2)
    if not r:
        return
    t, old_arm, pre = r
    if not d.check('reg_pre_second_restart_armed', old_arm == armed_id and bool(old_arm), (old_arm, armed_id)):
        return
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 2)
    binder = (d.edge or {}).get('binder') or {}
    d.check('reg_edge_approval_gone_2', binder.get('edge_approved') is not True and binder.get('active_authorization_id') is None,
            {k: binder.get(k) for k in ('binder_state', 'binder_reason', 'edge_approved', 'active_authorization_id')})
    if not released_with_new_evidence(d, out, 2, t, pre):
        return
    release_does_not_move(d, out, 2)
    d.check('reg_old_mission_unchanged', f.status(mid).get('status') == 'SUCCEEDED', f.status(mid).get('status'))
    new_approval_moves(d, out, f, lease)


RUNNERS = {'idle': run_idle, 'active': run_active, 'cancel': run_cancel, 'proof_fail': run_proof_fail, 'repeat': run_repeat,
           'repeat_armed': run_repeat_armed}
'''

chunks = list(patched('tests/vnet/i1r_scenario.py', [
    ("RUNNERS = {'idle': run_idle, 'active': run_active, 'cancel': run_cancel, 'proof_fail': run_proof_fail, 'repeat': run_repeat}\n", NEW),
]))
chunks += list(patched('analysis/reg_vrun.sh', [
    ('case "$sc" in i1r_idle|i1r_active|i1r_cancel|i1r_proof_fail|i1r_repeat|recover) ;;',
     'case "$sc" in i1r_idle|i1r_active|i1r_cancel|i1r_proof_fail|i1r_repeat|i1r_repeat_armed|recover) ;;'),
]))
with open(out, 'x') as f:
    f.write(''.join(chunks))
print('ok')
