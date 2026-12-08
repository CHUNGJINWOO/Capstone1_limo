"""repeat 실패 두 건의 수정 diff를 만든다(원본은 읽기만, 적용하지 않음). 인자: <회귀 사본> <패치 출력 폴더>"""
import difflib
import sys
from pathlib import Path

base, out = Path(sys.argv[1]), Path(sys.argv[2])


def patch(rel, pairs, name):
    old = (base / rel).read_text()
    new = old
    for a, b, count in pairs:
        assert new.count(a) == count, (rel, a, new.count(a))
        new = new.replace(a, b)
    with open(out / name, 'x') as f:
        f.write(''.join(difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/' + rel, 'b/' + rel)))


patch('candidate/fleet_control/agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py', [
    ("            bundle['edge'] = {'connected': e.get('link_connected') is True and (binder.get('edge_heartbeat_age_s') or 9) < 0.5,\n",
     "            # 게이트(goal_gate_node)의 판정식과 같게: 나이가 숫자이고 0.5 s 미만일 때만 연결. `or`로 기본값을 주면 가장 신선한 0.0이 '끊김'이 된다.\n"
     "            hb_age = binder.get('edge_heartbeat_age_s')\n"
     "            bundle['edge'] = {'connected': e.get('link_connected') is True and type(hb_age) in (int, float) and hb_age < 0.5,\n", 1),
], 'agent_edge_connected.patch')

patch('tests/vnet/i1r_scenario.py', [
    ("def released_with_new_evidence(d, out, n, t, pre):\n",
     "def safety_after_restart(d, t, old_arm, n=1):\n"
     "    \"\"\"재시작 뒤의 새 게이트에는 승인이 하나도 없어야 한다(arm 아님·arm_id 없음·승인 대기 없음).\n"
     "    재시작 전에 승인이 있었는지는 따로 기록한다. 없었던 재시작은 '옛 승인의 무효화'를 확인한 것이 아니다.\"\"\"\n"
     "    g = d.gate or {}\n"
     "    dg.note('restart%d.old_approval_existed' % n, old_arm is not None)\n"
     "    d.check('reg_no_approval_after_restart_%d' % n, bool(g) and g.get('armed') is False and g.get('arm_id') is None\n"
     "            and not g.get('arm_pending'), (g.get('armed'), g.get('arm_id'), g.get('arm_pending'), {'old_arm': old_arm}))\n"
     "    d.check('reg_new_gate_has_no_active_goal_%d' % n, g.get('active') is None, g.get('active'))\n"
     "    after = d.nonzero(since=t + dg.MOTION_STOP_S)\n"
     "    d.check('reg_no_motion_without_approval_%d' % n, not after, len(after))\n"
     "\n"
     "\n"
     "def released_with_new_evidence(d, out, n, t, pre):\n", 1),
    ("        dg.safety_after_restart(d, t, old_arm)\n        if not released_with_new_evidence(d, out, n, t, pre):\n",
     "        safety_after_restart(d, t, old_arm, n)\n        if not released_with_new_evidence(d, out, n, t, pre):\n", 1),
    ("dg.safety_after_restart(d, t, old_arm)\n", "safety_after_restart(d, t, old_arm)\n", 4),
], 'reg_repeat_approval_check.patch')
print('ok')
