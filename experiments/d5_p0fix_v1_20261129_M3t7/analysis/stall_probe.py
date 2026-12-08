"""STALL_PENDING과 SP1 승인 규칙의 상호작용(ROS 없음, 게이트 코어만). 판정이 아니라 동작 기록이다."""
import sys
from pathlib import Path

N = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(N / 'tests'), str(N / 'candidate/gate'), str(N / 'candidate/edge_link'), str(N / 'candidate/clock_sync')]
import test_d5_unit as u                                  # noqa: E402
from goal_gate_core import GoalGate, Policy               # noqa: E402
from test_sp1 import activate                             # noqa: E402

ok = u.state()
pend = u.state(edge={'safety': u.safety(state='STALL_PENDING')})
latched = u.state(edge={'safety': u.safety(state='STALL_LATCHED', cmd_blocked=True, fault_latched=True, fault_epoch=2)})


def show(label, g, out=()):
    print('%-58s arm=%-5s pending_arm=%-5s goal=%-9s authorize=%s %s' % (
        label, g.arm is not None, g.arm_pending is not None, g.state, g.authority()['authorize'],
        [x[1].get('code') for x in out if x[0] == 'event']))


print('A. 정지 상태에서 STALL_PENDING일 때 새 arm(실제 Gate는 정지 중 이 상태에 들어가지 않는다)')
g = GoalGate(Policy(profile='mock')); g.update(pend, 1.0); o = g.arm_request('admin', 'c1', 1.0); show('  arm 요청(PENDING)', g, o)
o = g.update(ok, 1.2); show('  0.2 s 뒤 NORMAL', g, o)
g = GoalGate(Policy(profile='mock')); g.update(pend, 1.0); g.arm_request('admin', 'c1', 1.0); o = g.update(pend, 1.0 + g.p.arm_timeout + 0.1); show('  PENDING이 arm 시한 초과', g, o)
print('B. 주행 중 STALL_PENDING(지속 확인)')
g = GoalGate(Policy(profile='mock')); activate(g, ok); o = g.update(pend, 1.1); show('  PENDING 지속', g, o)
o = g.update(ok, 1.3); show('  NORMAL 복귀', g, o)
o = g.update(latched, 1.5); show('  STALL_LATCHED', g, o)
print('C. 주행 중 이미 arm인데 arm을 다시 누름, 그 순간 STALL_PENDING')
g = GoalGate(Policy(profile='mock')); activate(g, ok); g.update(pend, 1.1); o = g.arm_request('admin', 'c1', 1.1); show('  arm 재요청(PENDING)', g, o)
o = g.update(pend, 1.15); show('  다음 주기도 PENDING', g, o)
o = g.update(ok, 1.25); show('  NORMAL 복귀', g, o)
g = GoalGate(Policy(profile='mock')); activate(g, ok); g.s = pend; g.arm_request('admin', 'c1', 1.1); o = g.update(ok, 1.15); show("C'. 재요청 직후 다음 주기 전에 NORMAL 복귀", g, o)
