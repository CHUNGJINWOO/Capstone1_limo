"""위치 유효성 래치와 안전 코어 연동 단위 시험(시각을 직접 넣는다)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE / 'safety'), str(HERE / 'localization/ekf_gate')]
import safety_core as S  # noqa: E402
import validity as V  # noqa: E402

OK = {'wheel': 0.02, 'imu': 0.01}


def run(v, t, secs, ages=OK, slam='A', ekf=True):
    for _ in range(int(secs / 0.1)):
        t += 0.1
        v.step(t, ages, slam, ekf)
    return t


def test_startup_never_latches():
    v = V.Validity()
    t = run(v, 0.0, 5.0, {'wheel': None, 'imu': 0.01})
    assert v.state == V.STARTING
    run(v, t, 2.5)
    assert v.state == V.VALID


def test_normal_jitter_does_not_invalidate():
    v = V.Validity()
    t = run(v, 0.0, 3.0)
    run(v, t, 1.0, {'wheel': 0.345, 'imu': 0.335})
    assert v.state == V.VALID


def test_gap_latches_until_new_slam_instance():
    v = V.Validity()
    t = run(v, 0.0, 3.0)
    t = run(v, t, 0.2, {'wheel': 0.52, 'imu': 0.01})
    assert v.state == V.INVALID and v.need() == 'NEW_SLAM_MAP'
    t = run(v, t, 30.0)                              # 통신만 복구
    assert v.state == V.INVALID
    v.initial_pose(t)                                # 맵핑에서는 초기 위치로 풀리지 않는다
    t = run(v, t, 1.0)
    assert v.state == V.INVALID
    t = run(v, t, 1.0, slam=None)
    assert v.state == V.INVALID
    run(v, t, 0.2, slam='B')
    assert v.state == V.VALID


def test_nav_needs_initial_pose_after_inputs_stable():
    v = V.Validity()
    t = run(v, 0.0, 3.0, slam=None)
    t = run(v, t, 0.2, {'wheel': None, 'imu': None}, slam=None)
    assert v.state == V.INVALID and v.need() == 'NEW_INITIAL_POSE'
    v.initial_pose(t)                                # 끊긴 동안 보낸 위치
    t = run(v, t, 0.5, slam=None)
    v.initial_pose(t)                                # 안정 시간 전
    t = run(v, t, 3.0, slam=None)
    assert v.state == V.INVALID
    v.initial_pose(t)
    run(v, t, 0.2, slam=None)
    assert v.state == V.VALID


def test_second_gap_discards_evidence():
    v = V.Validity()
    t = run(v, 0.0, 3.0, slam=None)
    t = run(v, t, 0.2, {'wheel': 1.0, 'imu': 0.01}, slam=None)
    t = run(v, t, 3.0, slam=None)
    v.initial_pose(t)
    t = run(v, t, 0.1, {'wheel': 1.0, 'imu': 0.01}, slam=None)
    run(v, t, 5.0, slam=None)
    assert v.state == V.INVALID and v.epoch == 1


def test_ekf_nonfinite_invalidates():
    v = V.Validity()
    t = run(v, 0.0, 3.0)
    run(v, t, 0.2, ekf=False)
    assert v.state == V.INVALID


def armed(loc='VALID'):
    c = S.SafetyCore(S.Limits(required=('scan', 'odom'), require_authority=False))
    t = 100.0
    for _ in range(200):
        t += 0.02
        c.sensor('scan', t, t, 0.0)
        c.sensor('odom', t, t, 0.0)
        c.origin(t)
        if loc:
            c.localization(t, loc)
        c.step(t)
    return c, t


def tick(c, t, secs, loc='VALID', cmd=0.1):
    out = (0.0, 0.0)
    for _ in range(int(secs / 0.02)):
        t += 0.02
        c.sensor('scan', t, t, 0.0)
        c.sensor('odom', t, t, 0.0)
        c.origin(t)
        if loc:
            c.localization(t, loc)
        c.command(t, cmd, 0, 0, 0, 0, 0)
        out = c.step(t)
    return t, out


def test_safety_blocks_invalid_and_stale_localization():
    c, t = armed()
    t, out = tick(c, t, 0.5)
    assert c.state == S.NORMAL and out[0] > 0
    t, out = tick(c, t, 0.1, loc='INVALID')
    assert c.state == S.LATCHED and out == (0.0, 0.0) and 'localization:INVALID' in c.reasons
    t, _ = tick(c, t, 1.0, loc='INVALID', cmd=0.0)
    assert not c.reset(t)[0]
    t, _ = tick(c, t, 1.0, cmd=0.0)
    assert c.state == S.LATCHED and c.reset(t)[0]
    c, t = armed()
    t, out = tick(c, t, 2.0, loc=None)
    assert c.state == S.LATCHED and 'localization:STALE' in c.reasons


def test_invalid_reason_added_to_existing_latch():
    c, t = armed()
    c.latch('odom:STALE')
    tick(c, t, 0.1, loc='INVALID', cmd=0.0)
    assert c.reasons[0] == 'odom:STALE' and 'localization:INVALID' in c.reasons


def test_safety_without_localization_topic_is_unchanged():
    c, t = armed(loc=None)
    t, out = tick(c, t, 3.0, loc=None)
    assert c.state == S.NORMAL and out[0] > 0
