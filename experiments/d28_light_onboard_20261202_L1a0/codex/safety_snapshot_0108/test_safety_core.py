"""경량 안전 판단의 시험: 결정 시나리오 + Hypothesis 무작위 사건열 + 고의 결함(양성 대조).
실행: PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider tests/test_safety_core.py
"""
import math
import random
import sys
from pathlib import Path

import pytest
from hypothesis import HealthCheck, given, settings, strategies as st

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'safety'))
import safety_core as S  # noqa: E402

SENS = ('scan', 'odom', 'depth', 'motion')


class Rig:
    """가짜 시계로 20 ms씩 진행하며 건강한 입력을 넣는다. 로봇은 명령대로 움직인다(걸림이 아닌 경우)."""

    def __init__(self, cls=S.SafetyCore, **lim):
        self.c = cls(S.Limits(**lim))
        self.t, self.x = 100.0, 0.0

    def run(self, secs, cmd=None, skip=(), stuck=False, out=None):
        o = (0.0, 0.0)
        for i in range(int(round(secs / 0.02))):
            self.t += 0.02
            if i % 5 == 0:
                if 'motion' not in skip:
                    self.c.motion_quality(self.t, 220.0)
                if 'scan' not in skip:
                    self.c.observability(self.t, 0.3)
                for name in SENS:
                    if name not in skip:
                        self.c.sensor(name, self.t, self.t, 0.01)
                if 'motion' not in skip:
                    self.c.motion_pose(self.t, self.x, 0.0)
            if cmd is not None:
                self.c.command(self.t, cmd[0], 0, 0, 0, 0, cmd[1])
            o = self.c.step(self.t)
            if not stuck:
                self.x += o[0] * 0.02
            if out is not None:
                out.append(o)
        return o


def armed(cls=S.SafetyCore):
    r = Rig(cls)
    r.run(1.0, cmd=(0.0, 0.0))
    assert r.c.state == S.NORMAL
    return r


def test_arms_only_when_healthy_and_zero():
    r = Rig()
    assert r.run(1.0, cmd=(0.1, 0.0)) == S.ZERO and r.c.state == S.INIT      # 움직임 명령이 이어지면 무장하지 않는다
    r.run(1.0, cmd=(0.0, 0.0))
    assert r.c.state == S.NORMAL
    r2 = Rig()
    r2.run(2.0, cmd=(0.0, 0.0), skip=('depth',))
    assert r2.c.state == S.INIT


def test_normal_motion_passes_and_reverse_blocked():
    r = armed()
    assert r.run(3.0, cmd=(0.12, 0.2)) == (0.12, 0.2)
    assert r.run(0.5, cmd=(-0.1, 0.0))[0] == 0.0


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_command_latches(bad):
    r = armed()
    r.c.command(r.t, bad, 0, 0, 0, 0, 0)
    assert r.c.step(r.t) == S.ZERO and r.c.state == S.LATCHED


@pytest.mark.parametrize('name', SENS)
def test_sensor_loss_latches_within_timeout(name):
    r = armed()
    r.run(0.5, cmd=(0.1, 0.0))
    out = []
    r.run(1.0, cmd=(0.1, 0.0), skip=(name,), out=out)
    assert r.c.state == S.LATCHED and out[int(0.5 / 0.02)] == S.ZERO


def test_invalid_data_latches_immediately():
    r = armed()
    r.c.sensor('odom', r.t, r.t + 0.01, 0.0, ok=False)
    assert r.c.step(r.t) == S.ZERO and r.c.state == S.LATCHED


def test_stale_or_frozen_stamp_counts_as_loss():
    r = armed()
    for _ in range(40):
        r.t += 0.02
        r.c.motion_quality(r.t, 220.0)
        for name in SENS:
            r.c.sensor(name, r.t, 100.5, 0.01) if name == 'scan' else r.c.sensor(name, r.t, r.t, 0.01)
        r.c.command(r.t, 0.0, 0, 0, 0, 0, 0)
        r.c.step(r.t)
    assert r.c.state == S.LATCHED and 'scan:STALE' in r.c.reasons


def test_command_timeout_zero_without_latch():
    r = armed()
    r.run(0.5, cmd=(0.1, 0.0))
    assert r.run(0.5) == S.ZERO and r.c.state == S.NORMAL
    assert r.run(0.2, cmd=(0.1, 0.0)) == (0.1, 0.0)


def test_stall_latches():
    r = armed()
    r.run(3.0, cmd=(0.12, 0.0), stuck=True)
    assert r.c.state == S.LATCHED and 'stall' in r.c.reasons


def test_estop_and_reset_without_restart():
    r = armed()
    r.c.set_estop(r.t, True)
    assert r.run(0.2, cmd=(0.1, 0.0)) == S.ZERO
    assert r.c.reset(r.t)[0] is False                       # 비상정지가 켜진 채로는 해제 불가
    r.c.set_estop(r.t, False)
    assert r.c.reset(r.t)[0] is False                       # 움직임 명령이 들어오는 중이면 해제 불가
    r.run(0.5)
    assert r.c.reset(r.t)[0] is True and r.c.state == S.INIT
    assert r.run(2.0, cmd=(0.1, 0.0)) == S.ZERO             # 해제 뒤 이어지는 옛 명령 흐름으로는 출발하지 않는다
    r.run(1.0, cmd=(0.0, 0.0))
    assert r.run(0.2, cmd=(0.1, 0.0)) == (0.1, 0.0)


@pytest.mark.parametrize('kw', [dict(max_vx=float('nan')), dict(cmd_timeout=float('inf')), dict(sensor_timeout=0.0),
                                dict(required=('scan',)), dict(max_vx=5.0)])
def test_bad_limits_refused(kw):
    with pytest.raises(ValueError):
        S.Limits(**kw)


# ---- 무작위 사건열 속성 시험 ----
value = st.one_of(st.floats(-1, 1), st.sampled_from([0.0, 0.1, 0.15, -0.1, float('nan'), float('inf'), 1e308]))
event = st.one_of(
    st.tuples(st.just('tick'), st.sampled_from([0.02, 0.1, 0.3, 0.5])),
    st.tuples(st.just('healthy'), st.integers(1, 40)),
    st.tuples(st.just('cmd'), value, value),
    st.tuples(st.just('bad'), st.sampled_from(SENS)),
    st.tuples(st.just('estop'), st.booleans()),
    st.tuples(st.just('foreign'), st.booleans()),
    st.tuples(st.just('reset'), st.just(0)),
)


def check_properties(cls, events):
    c = cls(S.Limits())
    t, last_cmd, latched, fresh_zero_needed, reached = 100.0, None, False, True, False
    seen = {}                                                  # 판정과 별개로 기록하는 센서 수신 시각
    quiet = t                                                  # 침묵 기준(마지막 명령·해제·시작), 판정과 별도
    for ev in events:
        kind = ev[0]
        if kind == 'tick':
            t += ev[1]
        elif kind == 'healthy':
            for _ in range(ev[1]):
                t += 0.1
                c.motion_quality(t, 220.0)
                c.observability(t, 0.3)
                for name in SENS:
                    c.sensor(name, t, t, 0.01)
                    seen[name] = t
                c.motion_pose(t, t * 1.0, 0.0)                 # 충분히 움직이는 것으로(걸림 아님)
                if last_cmd is None:
                    c.command(t, 0.0, 0, 0, 0, 0, 0)
                    quiet, fresh_zero_needed = t, False
                    c.step(t)
        elif kind == 'cmd':
            c.command(t, ev[1], 0, 0, 0, 0, ev[2])
            last_cmd = (t, ev[1], ev[2])
            quiet = t
            if not (math.isfinite(ev[1]) and math.isfinite(ev[2])):
                assert c.state == S.LATCHED, 'P5 비정상 명령은 래치'
            if ev[1] == 0.0 and ev[2] == 0.0:
                fresh_zero_needed = False
        elif kind == 'bad':
            c.sensor(ev[1], t, t, 0.0, ok=False)
            seen.pop(ev[1], None)
            assert c.state == S.LATCHED, 'P6 비정상 센서는 래치'
        elif kind == 'estop':
            c.set_estop(t, ev[1])
        elif kind == 'foreign':
            c.set_foreign_publisher(ev[1])
        elif kind == 'reset':
            was = c.state
            ok, _ = c.reset(t)
            if ok:
                assert was == S.LATCHED
                latched, fresh_zero_needed, last_cmd, quiet = False, True, None, t
        if c.state == S.LATCHED:
            latched = True
        if fresh_zero_needed and t - quiet >= 0.25 - 1e-9:
            fresh_zero_needed = False
        vx, wz = c.step(t)
        assert math.isfinite(vx) and math.isfinite(wz) and -1e-9 <= vx <= 0.151 and abs(wz) <= 0.501, 'P1 한도·후진'
        if latched:
            assert (vx, wz) == (0.0, 0.0), 'P3 래치 중 출력 0'
        if (vx, wz) != (0.0, 0.0):
            reached = True
            assert c.state == S.NORMAL and all(n in seen and t - seen[n] <= 0.38 for n in SENS), 'P2 건강할 때만(독립 장부)'
            assert last_cmd is not None and 0 <= t - last_cmd[0] <= 0.25 and wz == last_cmd[2] and vx == max(0.0, last_cmd[1]), 'P2 최신 명령만'
            assert not fresh_zero_needed, 'P4 해제 뒤 재출발 금지'
    return reached


@settings(database=None, max_examples=3000, deadline=None, suppress_health_check=list(HealthCheck))
@given(st.lists(event, max_size=60))
def test_properties(events):
    check_properties(S.SafetyCore, events)


def test_properties_reach_motion():
    """도달 확인: 속성 시험이 실제로 '움직이는 출력'까지 가 본다(빈 통과 방지)."""
    ev = [('healthy', 10), ('cmd', 0.1, 0.0), ('tick', 0.02)]
    assert check_properties(S.SafetyCore, ev) is True


def rand_events(rng):
    special = [0.0, 0.1, 0.15, -0.1, float('nan'), float('inf')]
    out = [('healthy', 8)]
    for _ in range(rng.randint(3, 25)):
        k = rng.choice(['tick', 'healthy', 'healthy', 'cmd', 'cmd', 'cmd', 'bad', 'estop', 'foreign', 'reset', 'reset'])
        if k == 'tick':
            out.append((k, rng.choice([0.02, 0.1, 0.3, 0.5, 1.2])))
        elif k == 'healthy':
            out.append((k, rng.randint(1, 20)))
        elif k == 'cmd':
            out.append((k, rng.choice(special), rng.choice(special)) if rng.random() < 0.4 else (k, 0.1, 0.0))
        elif k == 'bad':
            out.append((k, rng.choice(SENS)))
        elif k in ('estop', 'foreign'):
            out.append((k, rng.random() < 0.3))
        else:
            out.append((k, 0))
    return out


class NoNanCheck(S.SafetyCore):
    def command(self, now, vx, vy, vz, wx, wy, wz):
        self.cmd = (now, vx, wz)


class ResumeAfterReset(S.SafetyCore):
    def reset(self, now):
        ok = super().reset(now)
        if ok[0]:
            self.state, self.need_zero = S.NORMAL, False
        return ok


class IgnoreStale(S.SafetyCore):
    def faults(self, now):
        return ['estop'] if self.estop_active(now) else []


@pytest.mark.parametrize('mutant', [NoNanCheck, ResumeAfterReset, IgnoreStale])
def test_positive_control_mutants_are_caught(mutant):
    # [r2] 무작위 도구 안의 중첩 실행은 실행마다 검출이 달랐다 → 시드를 고정한 표준 난수 사건열로 검출을 확인한다.
    rng = random.Random(20261202)
    for i in range(4000):
        events = rand_events(rng)
        try:
            check_properties(mutant, events)
        except AssertionError:
            return
    pytest.fail('고의 결함을 4000개 사건열에서 찾지 못함: 속성 시험이 약하다')



def test_stall_report_mode_only_marks():
    """잠금 출력 무구동 시험용: 걸림은 표시만 하고 래치하지 않는다(기본은 래치)."""
    r = Rig(stall_latch=False)
    r.run(1.0, cmd=(0.0, 0.0))
    r.run(3.0, cmd=(0.12, 0.0), stuck=True)
    assert r.c.state == S.NORMAL and r.c.stall_suspect is True
    assert S.Limits().stall_latch is True


def test_low_or_missing_icp_quality_blocks():
    """대응점이 부족하거나 진단이 없으면 이동 근거로 인정하지 않는다: 무장 전이면 무장 불가, 무장 뒤면 래치."""
    r = Rig()
    for _ in range(100):                                    # 진단 없이
        r.t += 0.02
        for name in SENS:
            r.c.sensor(name, r.t, r.t, 0.01)
        r.c.step(r.t)
    assert r.c.state == S.INIT
    r2 = armed()
    r2.run(0.5, cmd=(0.1, 0.0))
    for _ in range(60):
        r2.t += 0.02
        r2.c.motion_quality(r2.t, 10.0)
        for name in SENS:
            r2.c.sensor(name, r2.t, r2.t, 0.01)
        r2.c.command(r2.t, 0.1, 0, 0, 0, 0, 0)
        out = r2.c.step(r2.t)
    assert r2.c.state == S.LATCHED and out == S.ZERO and 'motion:STALE' in r2.c.reasons
    r3 = armed()
    r3.c.motion_quality(r3.t, float('nan'))
    assert r3.c.state == S.LATCHED
    with pytest.raises(ValueError):
        S.Limits(min_icp_inliers=10.0)


@pytest.mark.parametrize('info', [0.0, 0.005, None])
def test_forward_motion_with_uncertain_observation_stops(info):
    """평행 벽(정보 작음)·판단 불가(None)에서 전진하면 정지. 제자리 회전은 이 규칙의 대상이 아니다(알려진 빈틈)."""
    def drive(r, cmd, secs):
        out = []
        for i in range(int(secs / 0.02)):
            r.t += 0.02
            r.c.motion_quality(r.t, 220.0)
            r.c.observability(r.t, info)
            for name in SENS:
                r.c.sensor(name, r.t, r.t, 0.01)
            r.x += cmd[0] * 0.02
            r.c.motion_pose(r.t, r.x, 0.0)
            r.c.command(r.t, cmd[0], 0, 0, 0, 0, cmd[1])
            out.append(r.c.step(r.t))
        return out
    r = armed()
    out = drive(r, (0.12, 0.0), 1.5)
    assert r.c.state == S.LATCHED and 'stall_uncertain' in r.c.reasons and out[-1] == S.ZERO
    assert sum(o != S.ZERO for o in out) <= int(0.5 / 0.02) + 2        # 약 0.5 s 안에 정지
    r2 = armed()
    assert drive(r2, (0.0, 0.3), 1.5)[-1] == (0.0, 0.3) and r2.c.state == S.NORMAL
