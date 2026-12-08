"""위치 유효성 래치와 안전 코어 연동 단위 시험(시각을 직접 넣는다)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(HERE / 'safety'), str(HERE / 'loc_v2/ekf_gate')]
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
    assert v.state == V.INVALID and v.need(t) == 'NEW_SLAM_MAP'
    t = run(v, t, 30.0)                              # 통신만 복구
    assert v.state == V.INVALID
    v.initial_pose(t, 0, 0)                          # 맵핑에서는 초기 위치로 풀리지 않는다
    t = run(v, t, 1.0)
    assert v.state == V.INVALID
    t = run(v, t, 1.0, slam=None)
    assert v.state == V.INVALID
    run(v, t, 0.2, slam='B')
    assert v.state == V.VALID


S9 = 1_000_000_000


def nav_lost():
    """NAV(SLAM 없음)에서 단절 뒤 입력이 안정된 상태. ROS 시각은 시험 시각과 같게 둔다."""
    v = V.Validity()
    t = nrun(v, 0.0, 3.0)
    t = nrun(v, t, 0.2, {'wheel': None, 'imu': None})
    return v, nrun(v, t, 3.0)


def nrun(v, t, secs, ages=OK):
    for _ in range(int(round(secs / 0.1))):
        t += 0.1
        v.step(t, ages, None, True, int(t * S9))
    return t


def pose(v, t, stamp=None, **kw):
    return v.initial_pose(t, int(t * S9), int(t * S9) if stamp is None else stamp, **kw)


def test_pose_alone_never_validates():
    v, t = nav_lost()
    assert pose(v, t)
    t = nrun(v, t, 30.0)
    assert v.state == V.INVALID and v.need(t) == 'AMCL_CONFIRM'


def test_confirm_alone_never_validates_and_order_is_enforced():
    v, t = nav_lost()
    pose(v, t)
    stamp = v.pose_stamp
    assert not v.operator(t, v.epoch, stamp)                      # 확정 전 확인
    assert not v.confirm(t, v.epoch + 1, stamp, 'CONFIRMED') and not v.confirm(t, v.epoch, stamp + 1, 'CONFIRMED')
    for _ in range(100):
        t = nrun(v, t, 0.2)
        assert v.confirm(t, v.epoch, stamp, 'CONFIRMED')
    assert v.state == V.INVALID and v.need(t) == 'OPERATOR_CHECK'
    assert v.operator(t, v.epoch, stamp)
    nrun(v, t, 0.1)
    assert v.state == V.VALID


def test_degraded_or_lapsed_confirm_drops_operator_ok():
    v, t = nav_lost()
    pose(v, t)
    v.confirm(t, v.epoch, v.pose_stamp, 'CONFIRMED')
    v.operator(t, v.epoch, v.pose_stamp)
    v.confirm(t, v.epoch, v.pose_stamp, 'DEGRADED')              # VALID가 되기 전에 확정 상실
    v.confirm(t, v.epoch, v.pose_stamp, 'CONFIRMED')
    nrun(v, t, 0.1)
    assert v.state == V.INVALID and not v.operator_ok
    v.operator(t, v.epoch, v.pose_stamp)
    t = nrun(v, t + 2.0, 0.1)                                     # 알림이 끊긴 뒤
    v.confirm(t, v.epoch, v.pose_stamp, 'CONFIRMED')
    assert not v.operator_ok


def test_bad_or_stale_pose_is_not_evidence_and_clears_previous():
    v, t = nav_lost()
    assert pose(v, t)
    assert not pose(v, t, stamp=int((t - 10) * S9)) and v.pose_stamp is None
    assert not pose(v, t, frame='odom') and not pose(v, t, values_ok=False)
    assert not pose(v, t, stamp=int((t + 5) * S9))
    assert pose(v, t)
    v.moved(0.1, 0.0)
    assert v.pose_stamp is None


def test_pose_made_during_gap_rejected_after_recovery():
    v, t = nav_lost()
    t = nrun(v, t, 0.2, {'wheel': 1.0, 'imu': 0.01})
    during = int(t * S9)
    t = nrun(v, t, 2.1)
    assert not pose(v, t, stamp=during)


def test_restart_while_ekf_running():
    v = V.Validity()
    v.restart()
    t = nrun(v, 0.0, 5.0)
    assert v.state == V.INVALID and v.need(t) == 'NEW_INITIAL_POSE'
    m = V.Validity()
    m.restart()
    t = run(m, 0.0, 3.0, slam='A')
    assert m.state == V.INVALID and m.need(t) == 'NEW_SLAM_MAP'
    run(m, t, 0.3, slam='B')
    assert m.state == V.VALID


def test_second_gap_discards_evidence():
    v, t = nav_lost()
    pose(v, t)
    t = nrun(v, t, 0.2, {'wheel': 1.0, 'imu': 0.01})
    nrun(v, t, 5.0)
    assert v.state == V.INVALID and v.pose_stamp is None and v.epoch == 2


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
