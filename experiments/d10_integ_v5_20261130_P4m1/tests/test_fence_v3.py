"""[V3 2026-11-29] Fence 책임 분리 단위 시험: 차단·재동기·연속성 세대·회복 불가 차단·무효 표본 폐기. ROS 없음.
실행: python3 -s -B tests/test_fence_v3.py"""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'candidate/central'))
sys.path.insert(0, str(ROOT / 'candidate/gate'))
from central_core import Fence, RECOVERABLE                     # noqa: E402
from goal_gate_core import identity                            # noqa: E402

T0 = 1_795_850_000_000_000_000
MS = 1_000_000
LIM = 500 * MS


def ev(epoch=1, since=T0, connected=True, boot='b1', session='edge-b1'):
    return {'session_id': session, 'epoch': epoch, 'since_ns': since, 'connected': connected, 'boot_id': boot}


class Rig:
    def __init__(self):
        self.f = Fence()
        self.now = T0 + 100 * MS
        assert self.f.edge_state(ev())

    def feed(self, streams=('scan', 'odom', 'tf'), dt=20, stamp_lag=5):
        self.now += dt * MS
        return {s: self.f.accept(s, self.now - stamp_lag * MS, self.now, LIM) for s in streams}


class FenceV3(unittest.TestCase):
    def test_first_session_opens_like_before(self):
        f = Fence()
        self.assertEqual(f.accept('scan', T0, T0, LIM), 'WAIT_EDGE_SESSION')
        self.assertTrue(f.edge_state(ev()))
        self.assertEqual(f.identity, ('edge-b1', 1))
        self.assertIsNone(f.block)

    def test_heartbeat_loss_blocks_then_resyncs_with_new_continuity(self):
        r = Rig()
        self.assertEqual(set(r.feed().values()), {None})
        old = r.now - 5 * MS
        r.f.stop('EDGE_HEARTBEAT_LOST', r.now)
        self.assertEqual(r.f.block, 'EDGE_HEARTBEAT_LOST')
        self.assertEqual(r.f.identity, ('edge-b1', 1))              # 재개 전에는 세대가 그대로(게이트는 block으로 이미 차단)
        self.assertEqual(r.f.accept('scan', r.now, r.now + 10 * MS, LIM), 'EDGE_HEARTBEAT_LOST')  # 끊긴 동안의 표본은 쓰지 않는다
        r.feed()                                                     # 하트비트가 아직 없다 → 다시 열지 않는다
        self.assertEqual(r.f.block, 'EDGE_HEARTBEAT_LOST')
        r.f.edge_state(ev())                                         # 하트비트 복구
        self.assertEqual(r.f.accept('scan', old - MS, r.now + 10 * MS, LIM), 'PRE_EPOCH')   # 끊김 이전 backlog 폐기
        self.assertEqual(r.f.block, 'EDGE_HEARTBEAT_LOST')           # 필수 입력이 새로 들어오기 전에는 닫혀 있다
        r.feed(('scan', 'odom'))
        self.assertEqual(r.f.block, 'EDGE_HEARTBEAT_LOST')           # tf가 아직
        r.feed(('tf',))
        self.assertIsNone(r.f.block)
        self.assertEqual(r.f.identity, ('edge-b1', 2))
        self.assertEqual(r.f.interruptions, {'EDGE_HEARTBEAT_LOST': 1})

    def test_input_stale_recovers_only_with_fresh_required_inputs(self):
        r = Rig()
        r.feed()
        r.f.stop('EDGE_INPUT_STALE', r.now)
        r.feed(('depth',))                                           # depth만으로는 다시 열지 않는다
        self.assertEqual(r.f.block, 'EDGE_INPUT_STALE')
        self.assertEqual(r.f.accept('scan', r.now - 600 * MS, r.now, LIM), 'PRE_EPOCH')   # 오래된 표본은 여전히 폐기
        r.feed()
        self.assertIsNone(r.f.block)
        self.assertEqual(r.f.identity[1], 2)

    def test_disconnect_blocks_until_reconnected(self):
        r = Rig()
        r.feed()
        self.assertFalse(r.f.edge_state(ev(connected=False)))
        self.assertEqual(r.f.block, 'EDGE_DISCONNECTED')
        r.feed()                                                     # 표본이 와도 연결이 끊긴 상태면 열지 않는다
        self.assertEqual(r.f.block, 'EDGE_DISCONNECTED')
        r.f.edge_state(ev())
        r.feed()
        self.assertIsNone(r.f.block)
        self.assertEqual(r.f.identity[1], 2)

    def test_new_sensor_epoch_same_boot_resyncs_and_drops_samples_before_it(self):
        r = Rig()
        r.feed()
        since = r.now + 50 * MS
        self.assertFalse(r.f.edge_state(ev(epoch=2, since=since)))
        self.assertEqual(r.f.block, 'EDGE_SESSION_CHANGED')
        self.assertEqual(r.f.accept('scan', since - MS, since + 10 * MS, LIM), 'PRE_EPOCH')
        r.now = since
        r.feed(stamp_lag=1)
        self.assertIsNone(r.f.block)
        self.assertEqual(r.f.identity, ('edge-b1', 2))

    def test_boot_change_is_not_recoverable_and_data_is_not_used(self):
        r = Rig()
        r.feed()
        self.assertFalse(r.f.edge_state(ev(boot='b2', session='edge-b2')))
        self.assertEqual(r.f.block, 'EDGE_BOOT_CHANGED')
        self.assertTrue(r.f.hard_blocked())
        for _ in range(5):
            self.assertEqual(set(r.feed().values()), {'EDGE_BOOT_CHANGED'})
        r.f.edge_state(ev(boot='b2', session='edge-b2'))
        self.assertEqual(r.f.block, 'EDGE_BOOT_CHANGED')
        self.assertEqual(r.f.identity, ('edge-b1', 1))

    def test_hard_reasons_never_reopen_even_during_resync(self):
        for reason in ('TF_AUTHORITY_CONFLICT', 'CAMERA_INFO_CHANGED', 'SCAN_FRAME_ID_MISMATCH', 'STATIC_CALIBRATION_CHANGED'):
            r = Rig()
            r.feed()
            r.f.stop('EDGE_INPUT_STALE', r.now)
            r.f.stop(reason)
            self.assertEqual(r.f.block, reason)
            self.assertEqual(set(r.feed().values()), {reason})
            r.f.stop('EDGE_HEARTBEAT_LOST')                          # 이후 회복 가능 사유가 와도 굳힌 사유를 바꾸지 않는다
            self.assertEqual(r.f.block, reason)
            self.assertNotIn(reason, RECOVERABLE)

    def test_first_cause_is_kept(self):
        r = Rig()
        r.feed()
        r.f.stop('EDGE_HEARTBEAT_LOST', r.now)
        r.f.stop('EDGE_INPUT_STALE', r.now)
        self.assertEqual(r.f.block, 'EDGE_HEARTBEAT_LOST')

    def test_every_reopen_changes_gate_identity_so_old_arm_is_invalid(self):
        r = Rig()
        r.feed()
        state = lambda: {'central': {'session': 'c1', 'edge_boot': 'b1', 'edge_session': list(r.f.identity)}, 'edge': {}}
        before = identity(state())
        for n in range(3):
            r.f.stop('EDGE_HEARTBEAT_LOST', r.now)
            r.f.edge_state(ev())
            r.feed()
            self.assertIsNone(r.f.block)
            after = identity(state())
            self.assertNotEqual(before, after)                       # arm·목표는 identity에 묶여 있다 → 자동 재개 없음
            before = after
        self.assertEqual(r.f.continuity, 4)

    def test_pre_session_hard_reason_still_blocks(self):
        f = Fence()
        f.stop('TF_AUTHORITY_CONFLICT')
        self.assertEqual(f.block, 'TF_AUTHORITY_CONFLICT')
        self.assertFalse(f.edge_state(ev()))


if __name__ == '__main__':
    unittest.main(verbosity=2)
