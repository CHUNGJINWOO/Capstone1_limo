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
            if i % 5 == 0 and 'authority' not in skip:
                self.c.authority(self.t, True)                  # 웹 Agent의 임무 권한 신호
            if cmd is not None:
                if 'origin' not in skip:
                    self.c.origin(self.t)                       # Nav2 controller 출력(명령의 출처)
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
value = st.one_of(st.floats(-1, 1), st.sampled_from([0.0, 0.1, 0.15, 0.1509, -0.1, float('nan'), float('inf'), 1e308]))
grant = st.sampled_from([True, True, False, None])      # 권한 신호: 허용 / 보류 / 보내지 않음
event = st.one_of(
    st.tuples(st.just('tick'), st.sampled_from([0.02, 0.1, 0.3, 0.45, 0.8, 1.2])),
    st.tuples(st.just('healthy'), st.integers(1, 40), grant, st.booleans()),
    st.tuples(st.just('cmd'), value, value),
    st.tuples(st.just('auth'), st.booleans()),
    st.tuples(st.just('bad'), st.sampled_from(SENS)),
    st.tuples(st.just('estop'), st.booleans()),
    st.tuples(st.just('foreign'), st.booleans()),
    st.tuples(st.just('reset'), st.just(0)),
)


def check_properties(cls, events):
    c = cls(S.Limits())
    t, last_cmd, latched, fresh_zero_needed, reached = 100.0, None, False, True, False
    seen = {}                                                  # 판정과 별개로 기록하는 센서 수신 시각
    auth, origin = None, None                                  # 판정과 별개로 기록하는 권한·출처
    quiet = t                                                  # 침묵 기준(마지막 명령·해제·시작), 판정과 별도

    def observe():
        nonlocal latched, fresh_zero_needed, reached
        if c.state == S.LATCHED:
            latched = True
        if fresh_zero_needed and t - quiet >= 0.25 - 1e-9:
            fresh_zero_needed = False
        vx, wz = c.step(t)
        assert math.isfinite(vx) and math.isfinite(wz) and 0 <= vx <= 0.15 and abs(wz) <= 0.5, 'P1 한도·후진'
        if latched:
            assert (vx, wz) == (0.0, 0.0), 'P3 래치 중 출력 0'
        if (vx, wz) != (0.0, 0.0):
            reached = True
            assert c.state == S.NORMAL and all(n in seen and t - seen[n] <= 0.38 for n in SENS), 'P2 건강할 때만(독립 장부)'
            assert last_cmd is not None and 0 <= t - last_cmd[0] <= 0.25, 'P2 최신 명령만'
            assert vx == min(max(0.0, last_cmd[1]), 0.15) and wz == min(max(last_cmd[2], -0.5), 0.5), 'P2 값'
            assert not fresh_zero_needed, 'P4 해제 뒤 재출발 금지'
            assert auth is not None and auth[1] and t - auth[0] <= S.AUTHORITY_TIMEOUT_S, 'P7 권한 있을 때만'
            assert origin is not None and t - origin <= S.ORIGIN_TIMEOUT_S, 'P8 명령 출처가 살아 있을 때만'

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
                if ev[2] is not None:
                    c.authority(t, ev[2])
                    auth = (t, ev[2])
                if ev[3]:
                    c.origin(t)
                    origin = t
                if last_cmd is None:
                    c.command(t, 0.0, 0, 0, 0, 0, 0)
                    quiet, fresh_zero_needed = t, False
                observe()
        elif kind == 'cmd':
            c.command(t, ev[1], 0, 0, 0, 0, ev[2])
            last_cmd = (t, ev[1], ev[2])
            quiet = t
            if not (math.isfinite(ev[1]) and math.isfinite(ev[2])):
                assert c.state == S.LATCHED, 'P5 비정상 명령은 래치'
            if ev[1] == 0.0 and ev[2] == 0.0:
                fresh_zero_needed = False
        elif kind == 'auth':
            c.authority(t, ev[1])
            auth = (t, ev[1])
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
                latched, fresh_zero_needed, last_cmd, quiet, auth = False, True, None, t, None
        observe()
    return reached


@settings(database=None, max_examples=3000, deadline=None, suppress_health_check=list(HealthCheck))
@given(st.lists(event, max_size=60))
def test_properties(events):
    check_properties(S.SafetyCore, events)


def test_properties_reach_motion():
    """도달 확인: 속성 시험이 실제로 '움직이는 출력'까지 가 본다(빈 통과 방지)."""
    ev = [('healthy', 10, True, True), ('cmd', 0.1, 0.0), ('tick', 0.02)]
    assert check_properties(S.SafetyCore, ev) is True


def rand_events(rng):
    special = [0.0, 0.1, 0.15, 0.1509, -0.1, float('nan'), float('inf')]
    out = [('healthy', 8, True, True)]
    for _ in range(rng.randint(3, 25)):
        k = rng.choice(['tick', 'healthy', 'healthy', 'healthy', 'cmd', 'cmd', 'cmd', 'auth', 'bad', 'estop', 'foreign', 'reset', 'reset'])
        if k == 'tick':
            out.append((k, rng.choice([0.02, 0.1, 0.3, 0.45, 0.8, 1.2])))
        elif k == 'healthy':
            out.append((k, rng.randint(1, 20), rng.choice([True, True, True, False, None]), rng.random() < 0.75))
        elif k == 'cmd':
            out.append((k, rng.choice(special), rng.choice(special)) if rng.random() < 0.4 else (k, 0.1, 0.0))
        elif k == 'auth':
            out.append((k, rng.random() < 0.6))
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


class IgnoreAuthority(S.SafetyCore):
    def authority_ok(self, now):
        return True


class IgnoreOrigin(S.SafetyCore):
    def origin_ok(self, now):
        return True


@pytest.mark.parametrize('mutant', [NoNanCheck, ResumeAfterReset, IgnoreStale, IgnoreAuthority, IgnoreOrigin])
def test_positive_control_mutants_are_caught(mutant):
    # [r2] 무작위 도구 안의 중첩 실행은 실행마다 검출이 달랐다 → 시드를 고정한 표준 난수 사건열로 검출을 확인한다.
    rng = random.Random(20261202)
    for i in range(20000):
        events = rand_events(rng)
        try:
            check_properties(mutant, events)
        except AssertionError:
            return
    pytest.fail('고의 결함을 20000개 사건열에서 찾지 못함: 속성 시험이 약하다')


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
            r.c.authority(r.t, True)
            r.c.origin(r.t)
            r.c.command(r.t, cmd[0], 0, 0, 0, 0, cmd[1])
            out.append(r.c.step(r.t))
        return out
    r = armed()
    out = drive(r, (0.12, 0.0), 1.5)
    assert r.c.state == S.LATCHED and 'stall_uncertain' in r.c.reasons and out[-1] == S.ZERO
    assert sum(o != S.ZERO for o in out) <= int(0.5 / 0.02) + 2        # 약 0.5 s 안에 정지
    r2 = armed()
    assert drive(r2, (0.0, 0.3), 1.5)[-1] == (0.0, 0.3) and r2.c.state == S.NORMAL


# ---- [01:4x] 명령 만료: 상위가 옛 Twist를 새 메시지로 반복 발행하는 경우 ----
MOVE = (0.1, 0.0)


def test_repeated_command_without_authority_never_moves():
    r = Rig()
    r.run(1.0, cmd=(0.0, 0.0), skip=('authority',))
    assert r.c.state == S.NORMAL                                   # 무장은 되지만(웹 START 조건)
    assert r.run(2.0, cmd=MOVE, skip=('authority',)) == S.ZERO and r.c.state == S.NORMAL


def test_authority_hold_is_zero_without_latch():
    r = armed()
    assert r.run(0.5, cmd=MOVE) == MOVE
    r.c.authority(r.t, False)                                      # PAUSE·STOP
    assert r.run(2.0, cmd=MOVE, skip=('authority',)) == S.ZERO and r.c.state == S.NORMAL
    assert r.run(0.2, cmd=MOVE) == MOVE                            # RESUME: 새 허용


def test_authority_silence_latches_even_with_repeating_command():
    r = armed()
    r.run(0.5, cmd=MOVE)
    out = []
    r.run(2.0, cmd=MOVE, skip=('authority',), out=out)             # Agent 종료, 옛 명령은 계속 도착
    assert r.c.state == S.LATCHED and 'authority:LOST' in r.c.reasons
    assert sum(o != S.ZERO for o in out) <= int(S.AUTHORITY_TIMEOUT_S / 0.02) + 1
    r.run(0.5)
    assert r.c.reset(r.t)[0] is True
    assert r.run(2.0, cmd=MOVE) == S.ZERO                          # 해제만으로 옛 흐름이 되살아나지 않는다


def test_repeating_command_without_origin_expires():
    r = armed()
    r.run(0.5, cmd=MOVE)
    out = []
    r.run(1.5, cmd=MOVE, skip=('origin',), out=out)                # 중간 노드가 혼자 반복 발행
    assert out[-1] == S.ZERO and r.c.state == S.NORMAL
    assert sum(o != S.ZERO for o in out) <= int(S.ORIGIN_TIMEOUT_S / 0.02) + 1


def test_loop_stall_latches():
    r = armed()
    r.run(0.5, cmd=MOVE)
    r.t += 0.8
    r.c.authority(r.t, True)
    r.c.origin(r.t)
    r.c.command(r.t, 0.1, 0, 0, 0, 0, 0)
    assert r.c.step(r.t) == S.ZERO and 'internal:LOOP_STALL' in r.c.reasons


def test_base_guard_required_for_motor_output():
    r = Rig(require_base_guard=True)
    r.run(1.5, cmd=(0.0, 0.0))
    assert r.c.state == S.INIT and 'base:NOT_GUARDED' in r.c.reasons
    for _ in range(3):
        r.c.base_guard(r.t, True)
        r.run(0.5, cmd=(0.0, 0.0))
    assert r.c.state == S.NORMAL
    r.c.base_guard(r.t, False)                                     # 드라이버가 사라졌거나 보호 모드가 아님
    assert r.run(0.1, cmd=MOVE) == S.ZERO and r.c.state == S.LATCHED


def test_output_clamped_to_driver_limits():
    r = armed()
    assert r.run(0.3, cmd=(0.1509, -0.5009)) == (0.15, -0.5) and r.c.state == S.NORMAL


def test_future_stamp_not_counted():
    r = armed()
    for _ in range(40):
        r.t += 0.02
        r.c.motion_quality(r.t, 220.0)
        for name in SENS:
            r.c.sensor(name, r.t, r.t + 0.9, -0.9) if name == 'odom' else r.c.sensor(name, r.t, r.t, 0.01)
        r.c.step(r.t)
    assert r.c.state == S.LATCHED and 'odom:STALE' in r.c.reasons


# ---- [12-02 사용자 승인 B] stall_uncertain만 '표시만' ----
def _drive_unclear(r, secs):
    out = []
    for _ in range(int(secs / 0.02)):
        r.t += 0.02
        r.c.motion_quality(r.t, 220.0)
        r.c.observability(r.t, None)                    # 앞뒤 이동을 볼 수 없음(평면 없음)
        for name in SENS:
            r.c.sensor(name, r.t, r.t, 0.01)
        r.x += 0.12 * 0.02
        r.c.motion_pose(r.t, r.x, 0.0)
        r.c.authority(r.t, True)
        r.c.origin(r.t)
        r.c.command(r.t, 0.12, 0, 0, 0, 0, 0.0)
        out.append(r.c.step(r.t))
    return out


def test_uncertain_latch_false_only_marks():
    r = Rig(uncertain_latch=False)
    r.run(1.0, cmd=(0.0, 0.0))
    out = _drive_unclear(r, 3.0)
    assert r.c.state == S.NORMAL and r.c.stall_suspect is True and out[-1] == (0.12, 0.0)
    r2 = Rig()                                          # 기본값은 그대로 래치
    r2.run(1.0, cmd=(0.0, 0.0))
    _drive_unclear(r2, 3.0)
    assert r2.c.state == S.LATCHED and 'stall_uncertain' in r2.c.reasons


def test_uncertain_latch_false_keeps_real_stall_and_other_latches():
    r = Rig(uncertain_latch=False)
    r.run(1.0, cmd=(0.0, 0.0))
    r.run(3.0, cmd=(0.12, 0.0), stuck=True)             # 관측 가능한 걸림(이동 없음)은 여전히 래치
    assert r.c.state == S.LATCHED and 'stall' in r.c.reasons
    r2 = Rig(uncertain_latch=False)
    r2.run(1.0, cmd=(0.0, 0.0))
    r2.run(1.0, cmd=(0.1, 0.0), skip=('scan',))         # 센서 끊김도 그대로
    assert r2.c.state == S.LATCHED
    r2.c.set_estop(r2.t, True)
    assert r2.c.state == S.LATCHED
    with pytest.raises(ValueError):
        S.Limits(uncertain_latch='no')


def test_stall_judge_latch_false_only_marks_real_stall():
    # [12-02 사용자 승인] stall_judge_latch=false면 관측된 걸림('stall')도 표시만 하고 계속 출력한다. 다른 래치는 그대로다.
    r = Rig(stall_judge_latch=False)
    r.run(1.0, cmd=(0.0, 0.0))
    r.run(3.0, cmd=(0.12, 0.0), stuck=True)
    assert r.c.state == S.NORMAL and r.c.stall_suspect is True
    r2 = Rig()                                          # 기본값은 그대로 래치
    r2.run(1.0, cmd=(0.0, 0.0))
    r2.run(3.0, cmd=(0.12, 0.0), stuck=True)
    assert r2.c.state == S.LATCHED and 'stall' in r2.c.reasons
    r3 = Rig(stall_judge_latch=False)
    r3.run(1.0, cmd=(0.0, 0.0))
    r3.run(1.0, cmd=(0.1, 0.0), skip=('scan',))         # 센서 끊김은 그대로 래치
    assert r3.c.state == S.LATCHED
    with pytest.raises(ValueError):
        S.Limits(stall_judge_latch='no')


def test_no_motion_input_disables_stall_judge_but_keeps_other_latches():
    # [12-02 사용자 지시] ICP를 뺀 구성: 필수 입력에 motion이 없으면 걸림 판정·표시가 없고(Nav2 진행 검사가 대신), 센서 끊김은 그대로 래치한다.
    r = Rig(required=('scan', 'odom', 'depth'))
    r.run(1.0, cmd=(0.0, 0.0))
    r.run(5.0, cmd=(0.12, 0.0), stuck=True, skip=('motion',))
    assert r.c.state == S.NORMAL and r.c.stall_suspect is False
    r2 = Rig(required=('scan', 'odom', 'depth'))
    r2.run(1.0, cmd=(0.0, 0.0))
    r2.run(1.0, cmd=(0.1, 0.0), skip=('scan', 'motion'))
    assert r2.c.state == S.LATCHED
