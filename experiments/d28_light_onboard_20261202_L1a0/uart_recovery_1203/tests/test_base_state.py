"""후보 safety_core의 /limo_base/state 처리 단위 시험. 학습 메모: 시각을 직접 넣어 ROS 없이 상태 전이만 본다."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'safety'))
import safety_core as S  # noqa: E402


def core():
    c = S.SafetyCore(S.Limits(required=('scan', 'odom'), require_authority=False))
    return c


def run(c, t, secs, cmd=None):
    out = (0.0, 0.0)
    for _ in range(int(secs / 0.02)):
        t += 0.02
        c.sensor('scan', t, t, 0.0)
        c.sensor('odom', t, t, 0.0)
        c.origin(t)
        if cmd is not None:
            c.command(t, cmd, 0, 0, 0, 0, 0)
        out = c.step(t)
    return t, out


def armed():
    c = core()
    t, _ = run(c, 100.0, 3.0)
    assert c.state == S.NORMAL
    t, out = run(c, t, 0.5, cmd=0.1)
    assert out[0] > 0                       # 양성 대조
    return c, t


def test_inhibited_latches_and_blocks_reset():
    c, t = armed()
    c.base_state('INHIBITED MCU_NOT_READY control_mode=3')
    t, out = run(c, t, 0.1, cmd=0.1)
    assert c.state == S.LATCHED and out == (0.0, 0.0) and 'base:DRIVER_INHIBITED' in c.reasons
    t, _ = run(c, t, 1.0)
    ok, why = c.reset(t)
    assert not ok and 'base:DRIVER_INHIBITED' in why


def test_ok_does_not_release_latch():
    c, t = armed()
    c.base_state('MCU_NOT_READY')
    c.base_state('OK')
    t, out = run(c, t, 1.0, cmd=0.1)
    assert c.state == S.LATCHED and out == (0.0, 0.0) and 'base:MCU_NOT_READY' in c.reasons
    t, _ = run(c, t, 1.0)
    assert c.reset(t)[0]


def test_not_ready_during_init_only_delays_arming():
    c = core()
    c.base_state('MCU_NOT_READY')
    t, _ = run(c, 100.0, 3.0)
    assert c.state == S.INIT
    c.base_state('OK')
    t, _ = run(c, t, 3.0)
    assert c.state == S.NORMAL              # 시작 중의 알림은 reset을 요구하지 않는다


def test_old_driver_without_topic_is_unchanged():
    c, t = armed()
    assert c.base_fault is None and c.state == S.NORMAL
