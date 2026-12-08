"""[Claude-06 12-04] Agent 쪽 거부 규칙(ROS 그래프 없이 객체만): 남의/옛 /initialpose, 다른 지도의 확인 요청, 오래된·중복 클릭."""
import json
import os
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(os.environ['CAPSTONE45_SNAPSHOT']) / 'fleet_control' / 'agent' / 'limo_robot_agent'))
from limo_robot_agent.autoloc_agent import AutoLocate     # noqa: E402


class Pub:
    def __init__(self): self.sent = []
    def publish(self, m): self.sent.append(json.loads(m.data))


def agent(status='CONFIRMED', gate_loc='INVALID'):
    a = AutoLocate.__new__(AutoLocate)
    robot = NS(create_subscription=lambda *x: None, create_publisher=lambda *x: Pub())
    a.al_init(robot)
    a.robot = robot
    a.map_loaded = a.map_now = 'digA'
    now = time.monotonic()
    a.odom_t, a.moving_t = now, now - 60
    a.status, a.detail, a.matches, a.pose_sent_t, a.lost_since = status, '', [], now, None
    a.applied_seq = 3
    a.my_stamps = {2: 500, 3: 1000}
    a.current_pose = (1000, 1.0, 2.0, 0.0, 1.0)
    a.request = {'map_version_id': 'mapA', 'request_id': 7}
    a.on_gate({'ok': True, 'localization': gate_loc, 'localization_boot': 'gb1', 'localization_epoch': 2, 'localization_pose_stamp': 1000, 'reasons': [],
               'localization_map_required': True, 'localization_map_digest': 'digA'})
    return a


def ipose(stamp, x=1.0, y=2.0, qz=0.0, qw=1.0):
    return NS(header=NS(stamp=NS(sec=stamp // 1_000_000_000, nanosec=stamp % 1_000_000_000)),
              pose=NS(pose=NS(position=NS(x=x, y=y), orientation=NS(z=qz, w=qw))))


def click(**kw):
    c = dict(id=1, age_s=0.5, seq=3, stamp='1000', boot='gb1', epoch=2, map_version_id='mapA', request_id=7)
    c.update(kw)
    return {'pose_check': c}


class InitialPose(unittest.TestCase):
    def test_own_resend_keeps_confirmation(self):
        a = agent(); a.on_any_initialpose(ipose(1000))
        self.assertEqual(a.status, 'CONFIRMED')

    def test_foreign_old_or_altered_drops(self):
        for m in (ipose(999), ipose(500), ipose(1000, x=1.5), ipose(1000, qz=1.0, qw=0.0)):
            for s in ('CONVERGING', 'CONFIRMED', 'DEGRADED'):
                a = agent(s); a.on_any_initialpose(m)
                self.assertEqual(a.status, 'WAIT_INITIAL_POSE', (m, s))
                self.assertIsNone(a.verify)


class Check(unittest.TestCase):
    def test_valid_click_goes_to_gate_once(self):
        a = agent(); a.al_operator_check(click()); a.al_operator_check(click())
        self.assertEqual(a.check_pub.sent, [{'gate_boot': 'gb1', 'epoch': 2, 'pose_stamp_ns': 1000, 'map_digest': 'digA'}])

    def test_refusals(self):
        for bad in (dict(map_version_id='mapB'), dict(map_version_id=None), dict(request_id=6), dict(age_s=11), dict(age_s=-1), dict(age_s=None),
                    dict(seq=2), dict(stamp='500'), dict(boot='old'), dict(epoch=1)):
            a = agent(); a.al_operator_check(click(**bad))
            self.assertEqual(a.check_pub.sent, [], bad)
            self.assertIn('discarded', a.verify_note)

    def test_moving_or_unconfirmed(self):
        a = agent(); a.moving_t = time.monotonic(); a.al_operator_check(click()); self.assertEqual(a.check_pub.sent, [])
        a = agent('CONVERGING'); a.al_operator_check(click()); self.assertEqual(a.check_pub.sent, [])

    def test_eye_wait_click_stays_local(self):
        for bad, want in ((dict(), False), (dict(map_version_id='mapB'), True), (dict(age_s=30), True)):
            a = agent('CONVERGING', gate_loc='VALID')
            a.verify = dict(seq=3, x=1.0, y=2.0, need_eye=True, t=time.monotonic())
            self.assertTrue(a.eye_waiting())
            a.al_operator_check(click(**bad))
            self.assertEqual(a.verify['need_eye'], want, bad)
            self.assertEqual(a.check_pub.sent, [])                       # 확정 단계의 확인은 관문에 보내지 않는다


if __name__ == '__main__':
    unittest.main()
