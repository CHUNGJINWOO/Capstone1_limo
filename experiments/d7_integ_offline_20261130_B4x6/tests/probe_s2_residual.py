"""[D7 2026-11-30 Claude-03] S2 패치 뒤에 남는 동작을 관찰한다(게이트 코어만, ROS·DDS 없음).

판정(PASS/FAIL)을 내리지 않고 실제 상태만 출력한다. 사용: python3 -s -B probe_s2_residual.py <candidate/와 tests/가 있는 사본>
"""
import sys
from pathlib import Path

TREE = Path(sys.argv[1]).resolve()
sys.path[:0] = [str(TREE / 'candidate/gate'), str(TREE / 'tests')]
import test_d5_unit as u                                         # noqa: E402


def running():
    """[학습 주석] arm과 START가 정상으로 끝나 RUNNING이 된 게이트를 만든다(정상 대조의 출발점)."""
    g = u.GoalGate()
    g.update(u.state(), 1.0)
    g.arm_request('admin', 'c1', 1.0)
    g.update(u.state(), 1.0)
    g.mapping_op('start', 1.0)
    assert g.mapping == 'RUNNING'
    return g


def codes(actions):
    return [a[1].get('code') for a in actions if a[0] == 'event' and a[1].get('type') == 'mapping_rejected']


g = running()                                                    # R1: 정지 요청 뒤 pause로 바꾸면 어떻게 되나
g.mapping_op('stop', 2.0)
r = g.mapping_op('pause', 2.1)
print('R1 stop->pause: rejected=%s state=%s' % (codes(r), g.mapping))
g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': 1.2}), 3.4)
print('R1 after stationary: state=%s' % g.mapping)
r = g.mapping_op('resume', 3.5)
print('R1 resume: rejected=%s explore_on=%s state=%s' % (codes(r), ('explore', True) in r, g.mapping))

g = running()                                                    # R2: 정지 요청 전부터 쌓인 정지 시간이 바로 인정되나
g.mapping_op('pause', 2.0)
g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': 30.0}), 2.01)
print('R2 10 ms after pause, stationary_s=30 (all before request): state=%s' % g.mapping)

g = running()                                                    # R3: PAUSED에서 START
g.mapping_op('pause', 2.0)
g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': 1.2}), 3.3)
r = g.mapping_op('start', 3.4)
print('R3 start from PAUSED: rejected=%s explore_on=%s' % (codes(r), ('explore', True) in r))
