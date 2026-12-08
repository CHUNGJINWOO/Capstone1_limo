#!/usr/bin/env python3
"""기존 RMF 정책 시험(D4 이전 계약)의 모의 객체만 현재 계약에 맞춰 두 어댑터의 판정을 비교한다. 진단용이며 합격 판정이 아니다.

변형 legacy: 분산 보고 없음. 변형 distributed: 로봇이 분산 보고를 하고, 지도 설정을 받는 어댑터에는 같은 지도를 설정한다.
사용: python3 -s -B compare_rmf_policy.py <rmf_adapter 폴더> <legacy|distributed>
"""
import inspect
import sys
from pathlib import Path

adapter, variant = Path(sys.argv[1]).resolve(), sys.argv[2]
sys.path.insert(0, str(adapter))
from limo_rmf_adapter.runner import MissionRunner          # noqa: E402

source = (adapter / 'tests/test_runner_policy.py').read_text()


def swap(old, new):
    global source
    assert source.count(old) == 1, old
    source = source.replace(old, new)


swap("    def get_me(self): self._chk(); return {'name': self.me}",
     "    def get_me(self): self._chk(); return {'name': self.me, 'role': 'rmf'}\n"
     "    def get_lease(self, r):\n        self._chk()\n        return None if self.lease_deny else {'owner': self.me, 'epoch': 1, 'lease_id': 'lease_1', 'remaining_s': 20}")
swap("    def create_mission(self, r, goal, key, note=''):", "    def create_mission(self, r, goal, key, note='', **kw):")
if variant == 'distributed':
    swap("        self.auto_cancel = True;", "        self.robot['distributed'] = {'motion_allowed': True, 'map_id': 'floor-a', 'map_version': 'v1'}\n        self.auto_cancel = True;")
    if 'expected_map' in inspect.signature(MissionRunner.__init__).parameters:
        swap("log=lambda *_: None, poll_s=0.02, **kw)", "log=lambda *_: None, poll_s=0.02, expected_map=('floor-a', 'v1'), **kw)")
        direct = "MissionRunner(f, 'ROBOT_USER', sp, log=lambda *_: None, poll_s=0.02)"      # 재시작 장면은 make() 없이 만든다
        assert source.count(direct) == 2
        source = source.replace(direct, direct[:-1] + ", expected_map=('floor-a', 'v1'))")
swap("sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))", "pass")
try:
    exec(compile(source, 'policy', 'exec'), {'__name__': '__main__', '__file__': str(adapter / 'tests/x.py')})
except SystemExit:
    pass
except Exception as e:
    print('  [ABORT]', type(e).__name__, str(e)[:120])
