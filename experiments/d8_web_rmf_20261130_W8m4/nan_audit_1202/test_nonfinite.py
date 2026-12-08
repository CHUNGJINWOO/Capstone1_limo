"""[Claude-04] 속도 명령 경로(파이썬)와 웹 판정의 비정상 값(NaN·±Inf·잘못된 형) 속성 시험. ROS 노드·DDS 없음(rclpy 메시지 형만).

환경 변수 BUNDLE = v6s1 배포 묶음, CAND = 통합 후보 candidate. MUTATE=<이름>이면 해당 함수의 방어를 지운 사본을 시험한다(양성 대조:
그 시험이 실패해야 도구가 유효하다).
"""
import importlib
import json
import math
import os
import sys
import types
import unittest
from collections import defaultdict
from pathlib import Path

from hypothesis import HealthCheck, given, settings
from hypothesis import strategies as st

BUNDLE = Path(os.environ['BUNDLE'])
CAND = Path(os.environ['CAND'])
MUTATE = os.environ.get('MUTATE', '')
sys.path[:0] = [str(BUNDLE / 'watchdog_site'), str(CAND / 'edge_link'), str(CAND / 'fleet_control/server')]

import limo_robot_agent  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402


def load(name, path, mutations=()):
    """원본 소스를 읽어 새 모듈로 만든다. 변형은 정확히 한 곳이어야 한다."""
    src = Path(path).read_text()
    for old, new in mutations:
        assert src.count(old) == 1, (name, old, src.count(old))
        src = src.replace(old, new)
    mod = types.ModuleType(name)
    mod.__file__ = str(path)
    mod.__package__ = name.rpartition('.')[0]
    sys.modules[name] = mod
    exec(compile(src, str(path), 'exec'), mod.__dict__)
    return mod


W = BUNDLE / 'watchdog_site/limo_robot_agent'
SC = load('limo_robot_agent.speed_clamp', W / 'speed_clamp.py', [('return type(x) in (int, float) and math.isfinite(x)', 'return True')] if MUTATE == 'clamp' else [])
AR = load('limo_robot_agent.velocity_arbiter', W / 'velocity_arbiter.py',
          [('if not all(type(x) in (float, int) and math.isfinite(x) for x in (t, v, w)) or not', 'if not')] if MUTATE == 'arbiter' else [])
MW = load('limo_robot_agent.motion_watchdog', W / 'motion_watchdog.py', [('if not _finite_twist(msg):', 'if False:')] if MUTATE == 'watchdog' else [])
BD = load('d5_command_binder', CAND / 'edge_link/d5_command_binder.py',
          [('if not (math.isfinite(vx) and math.isfinite(wz)):', 'if False:')] if MUTATE == 'binder' else [])
DS = load('fleet_server.distributed', CAND / 'fleet_control/server/fleet_server/distributed.py',
          [('return value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else None', 'return value if type(value) in (int, float) else None')]
          if MUTATE == 'view' else [])
from limo_robot_agent import safety_protocol as SP  # noqa: E402

CFG = settings(database=None, max_examples=3000, deadline=None, suppress_health_check=list(HealthCheck))
anyf = st.floats(allow_nan=True, allow_infinity=True)
junk = st.one_of(anyf, st.integers(), st.booleans(), st.none(), st.text(max_size=5), st.lists(anyf, max_size=2))
json_like = st.recursive(junk, lambda c: st.one_of(st.lists(c, max_size=3), st.dictionaries(st.text(max_size=8), c, max_size=4)), max_leaves=12)


class Watchdog(unittest.TestCase):
    @CFG
    @given(st.sampled_from(['manual', 'auto', None]), anyf, anyf)
    def test_clamp_output_is_finite_and_within_static(self, scope, v, w):
        clamp = SC.WatchdogSpeedClamp(state_path='')
        m = Twist(); m.linear.x, m.angular.z = v, w
        out = clamp.apply(scope, m)
        top = SC.STATIC_DEFAULT[scope or 'auto']
        self.assertTrue(math.isfinite(out.linear.x) and math.isfinite(out.angular.z), (v, w))
        self.assertTrue(-top['reverse'] <= out.linear.x <= top['forward'] and abs(out.angular.z) <= top['angular'], (scope, v, w, out.linear.x))
        if not (math.isfinite(v) and math.isfinite(w)):
            self.assertEqual((out.linear.x, out.angular.z), (0.0, 0.0), (v, w))

    @CFG
    @given(st.sampled_from(['manual', 'auto']), junk, junk, junk, junk)
    def test_limit_messages_never_exceed_static_or_become_nonfinite(self, scope, lin, ang, gen, rid):
        clamp = SC.WatchdogSpeedClamp(state_path='', mono=lambda: 100.0)
        data = {'agent_boot_id': 'b', 'binding': ['a', 1, 'c'], 'scopes': {scope: {'max_linear_mps': lin, 'max_angular_rps': ang, 'generation': gen, 'request_id': rid}}}
        try:
            clamp.accept(data, 'b', True)
        except Exception as error:                      # noqa: BLE001
            self.fail('accept raised %s for %r' % (type(error).__name__, data))
        fwd, rev, a = clamp.limits(scope)
        top = SC.STATIC_DEFAULT[scope]
        self.assertTrue(all(math.isfinite(x) for x in (fwd, rev, a)))
        self.assertTrue(0 < fwd <= top['forward'] and 0 < a <= top['angular'], (data, fwd, a))

    @CFG
    @given(st.tuples(anyf, anyf, anyf, anyf, anyf, anyf), st.sampled_from(['nav']))
    def test_nonfinite_twist_is_never_forwarded(self, six, channel):
        calls = []
        fake = types.SimpleNamespace(shutting_down=False, _stop_requested=False, state=MW.AUTHORIZED, input_ok=True, manual_input_ok=True,
                                     last_tick=None, self_stall=0.25, counters=defaultdict(int))
        fake._publish_zero = lambda: calls.append('zero')
        fake._publish_authorized = lambda msg, *a: calls.append('forward')
        m = Twist(); m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z = six
        MW.MotionWatchdog._on_channel_cmd(fake, channel, m)
        self.assertEqual(calls, ['forward'] if all(map(math.isfinite, six)) else ['zero'], six)


class Arbiter(unittest.TestCase):
    @CFG
    @given(st.sampled_from([True, False, None, 1]), st.one_of(st.none(), st.tuples(st.one_of(anyf, st.just(10.0)), junk, junk)), st.one_of(anyf, st.just(10.0), st.just(10.1)))
    def test_selected_command_is_finite_and_capped(self, allowed, sample, now):
        v, w = AR.select_nav(allowed=allowed, sample=sample, now=now)
        self.assertTrue(math.isfinite(v) and math.isfinite(w), (sample, now))
        self.assertTrue(AR.NAV_LINEAR[0] <= v <= AR.NAV_LINEAR[1] and abs(w) <= AR.NAV_TURN)
        if allowed is not True:
            self.assertEqual((v, w), (0.0, 0.0))
        if sample is not None and not all(type(x) in (float, int) and math.isfinite(x) for x in sample):
            self.assertEqual((v, w), (0.0, 0.0), sample)


class Binder(unittest.TestCase):
    @CFG
    @given(anyf, anyf, st.floats(min_value=0, max_value=1e6), st.floats(min_value=0, max_value=0.5))
    def test_limited_twist_is_finite_and_capped(self, vx, wz, now, age):      # 나이를 시한 안팎으로 두어 값 검사까지 도달한다
        b = BD.CommandBinder()
        b.on_twist(now - age, vx, wz)
        v, w = b._limited_twist(now)
        self.assertTrue(math.isfinite(v) and math.isfinite(w), (vx, wz))
        self.assertTrue(0.0 <= v <= b.cfg.max_vx and abs(w) <= b.cfg.max_wz, (vx, wz, v, w))
        if not (math.isfinite(vx) and math.isfinite(wz)):
            # 유한·범위 안만 보면 부족하다: 검사가 없으면 min/max가 NaN을 상한값(최대 속도)으로 바꾼다. 비정상 입력은 정확히 0이어야 한다.
            self.assertEqual((v, w), (0.0, 0.0), (vx, wz))


class Agent(unittest.TestCase):
    @CFG
    @given(junk, junk)
    def test_accepted_safety_context_has_finite_ordered_times(self, issued, expires):
        raw = {k: 'x' for k in SP.REQUIRED_SAFETY_CONTEXT_FIELDS}
        raw.update(version=SP.SAFETY_CONTRACT_VERSION, fault_epoch=0, operation_revision=0, map_epoch=0, localization_epoch=0, lease_epoch=0,
                   issued_at=issued, expires_at=expires)
        sc, _ = SP.parse_safety_context(raw)
        if sc is not None:
            self.assertTrue(math.isfinite(sc['issued_at']) and math.isfinite(sc['expires_at']) and sc['expires_at'] > sc['issued_at'])


class WebView(unittest.TestCase):
    @CFG
    @given(json_like, junk, junk, st.sampled_from([True, False, None, 'true']))
    def test_runtime_view_never_raises_nor_opens_on_junk(self, state_distributed, data_age, report_age, online):
        import time
        state = {'distributed': state_distributed}
        if isinstance(state_distributed, dict):
            state['distributed'] = dict(state_distributed, edge={'connected': True, 'report_age_s': report_age, 'sensors': {'lidar': {'age_s': data_age}}})
        view = DS.runtime_view({'state': state, 'state_ts': time.time(), 'online': online})
        self.assertIs(view['motion_allowed'], False)
        self.assertIs(view['drive_authority'], False)
        lidar = view['sensors']['lidar']
        if lidar['status'] == 'FRESH':
            self.assertTrue(online is True and type(data_age) in (int, float) and math.isfinite(data_age) and 0 <= data_age <= 2
                            and type(report_age) in (int, float) and math.isfinite(report_age) and 0 <= report_age <= 2, (data_age, report_age))
        if lidar['data_age_s'] is not None:
            self.assertTrue(math.isfinite(lidar['data_age_s']) and lidar['data_age_s'] >= 0, (data_age, report_age))


class Predicted(unittest.TestCase):
    """코드 판독 반례의 재현. 통과 = '예측대로 재현됨'. 정상 동작 보증이 아니다."""

    def watchdog_fault(self, timeout):
        fake = types.SimpleNamespace(hb_unhealthy=False, hb_t=0.0, hb_timeout=timeout, loop_age=0.01, loop_timeout=0.5, gate_t=0.0, gate_timeout=timeout,
                                     input_ok=True, manual_input_ok=True, source_conflict_t=None, clamp=None, status_pubs=0)
        return MW.MotionWatchdog.supervisor_fault(fake, 1000.0)

    def test_F1_nan_timeout_parameter_disables_loss_detection(self):
        finite, nan = self.watchdog_fault(0.3), self.watchdog_fault(float('nan'))
        print('[F1] heartbeat/gate 1000 s old: timeout=0.3 ->', finite, '| timeout=NaN ->', nan)
        self.assertEqual(finite, 'AGENT_HEARTBEAT_LOST')
        self.assertNotIn(nan, ('AGENT_HEARTBEAT_LOST', 'SAFETY_GATE_STATUS_LOST'))


if __name__ == '__main__':
    unittest.main(verbosity=2)
