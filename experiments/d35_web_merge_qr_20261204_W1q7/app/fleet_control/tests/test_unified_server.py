"""[2026-12-04 통합] 통합 서버에서 새로 고친 것의 시험: 구버전/신버전 Agent 의 초기 위치, 임무 제한 시간, 지도·요청 대조(fence), 두 프로파일 옵션.

학습 메모: 거부 시험마다 같은 구성에서 허용되는 양성 대조를 둔다. 합성 로봇 보고만 쓰며 ROS·실차는 없다.
"""
import os
import subprocess
import sys
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import test_guide_onboard as guide                                  # noqa: E402
from fleet_server.service import ApiError                           # noqa: E402

OPER = guide.OPER


class Unified(guide.Onboard):
    def setUp(self):
        super().setUp()
        self.mvid = self.mv['map_version_id']

    def pose(self):
        self.f.robots['R']['state_ts'] = time.time()
        return self.f.request_navigation('R', OPER.name, {'action': 'INITIAL_POSE', 'epoch': self.epoch, 'x': 0.0, 'y': 0.0, 'yaw': 0.0})

    def loc(self):
        return self.f.robots['R']['state']['localization']

    def refused(self, code):
        before = self.f._nav_load('R')['initial_pose']['seq']
        with self.assertRaises(ApiError) as e:
            self.pose()
        self.assertEqual(e.exception.code, code)
        self.assertEqual(self.f._nav_load('R')['initial_pose']['seq'], before)

    def test_legacy_agent_without_inputs_accepts_initial_pose(self):
        self.assertNotIn('inputs', self.loc())
        self.assertIsNone(self.f._nav_load('R')['initial_pose'].get('by'))
        self.pose()
        self.assertEqual(self.f._nav_load('R')['initial_pose'].get('by'), OPER.name)

    def test_new_agent_healthy_inputs_accepts(self):
        self.loc()['inputs'] = {'ok': True}
        self.pose()

    def test_new_agent_unhealthy_or_malformed_inputs_refused(self):
        for bad in ({'ok': False}, {}, None, {'ok': 'true'}, {'ok': None}):
            self.loc()['inputs'] = bad
            self.refused('inputs_not_healthy')

    def test_legacy_agent_gets_no_recovery_or_candidate_path(self):
        for body, code in (({'action': 'INITIAL_POSE_CANDIDATE', 'search_id': 'x', 'candidate_id': 0}, 'candidates_not_current'),
                           ({'action': 'POSE_CHECK', 'map_version_id': self.mvid, 'session_id': 'x'}, 'nothing_to_check')):
            self.f.robots['R']['state_ts'] = time.time()
            with self.assertRaises(ApiError) as e:
                self.f.request_navigation('R', OPER.name, dict(body, epoch=self.epoch))
            self.assertEqual(e.exception.code, code)

    def mission(self, key, **kw):
        self.f.robots['R']['state_ts'] = time.time()
        return self.f.create_mission('R', 'navigate_to_pose', {'frame_id': 'map', 'x': 0.0, 'y': 0.0, 'yaw_rad': 0.0}, idempotency_key=key,
                                     created_by=OPER.name, lease_epoch=self.epoch, **kw)

    def expiry(self, view):
        row = self.db.one('SELECT created_at, expires_at FROM commands WHERE mission_id=?', (view['mission_id'],))
        return row['expires_at'] - row['created_at']

    def test_mission_ttl_follows_command_ttl_when_unset(self):
        self.f.cfg.command_ttl_s = 45
        self.assertAlmostEqual(self.expiry(self.mission('t1')[0]), 45, delta=1)

    def test_mission_ttl_option_overrides(self):
        self.f.cfg.mission_ttl_s = 200
        self.assertAlmostEqual(self.expiry(self.mission('t2')[0]), 200, delta=1)

    def test_guide_refused_while_nav2_not_ready(self):
        """Nav2 액션 서버가 없거나 보고가 없으면 방문자 요청을 접수하지 않는다. 정상 보고는 같은 구성에서 접수된다(양성 대조)."""
        st = self.f.robots['R']['state']
        for bad in (None, {}, {'status': 'UNAVAILABLE', 'action_server_ready': False}, {'status': 'READY', 'action_server_ready': 'true'},
                    {'status': 'UNKNOWN', 'action_server_ready': True}):
            st['nav2'] = bad; st_ts = self.f.robots['R']; st_ts['state_ts'] = time.time()
            self.assertEqual(self.f.destination_block(self.d)[0], 'ROBOT_NOT_READY', bad)
        self.assertEqual(self.missions_count(), 0)
        for good in ('READY', 'ACTIVE_GOAL'):
            st['nav2'] = {'status': good, 'action_server_ready': True}; self.f.robots['R']['state_ts'] = time.time()
            self.assertIsNone(self.f.destination_block(self.d), good)

    def test_fence_refuses_changed_map_or_load_request(self):
        for kw in ({'expected_map_version_id': 'other'}, {'expected_map_version_id': self.mvid, 'expected_navigation_request_id': 99}):
            with self.assertRaises(ApiError) as e:
                self.mission('f-' + str(len(kw)), **kw)
            self.assertEqual(e.exception.code, 'map_version_mismatch')
        self.assertEqual(self.missions_count(), 0)
        self.mission('f-ok', expected_map_version_id=self.mvid, expected_navigation_request_id=7)
        self.assertEqual(self.missions_count(), 1)

    def missions_count(self):
        return self.db.one('SELECT COUNT(*) n FROM missions')['n']


# 상속한 안내 시험은 test_guide_onboard.py 에서 이미 돈다. 여기서는 새 항목만 센다.
for _name in [n for n in dir(guide.Onboard) if n.startswith('test_')]:
    if _name not in Unified.__dict__:
        setattr(Unified, _name, None)


class ProfileOption(unittest.TestCase):
    SERVER = str(HERE.parent / 'server')

    def serve(self, *flags):
        import tempfile
        from fleet_server.auth import init_tokens
        data = tempfile.mkdtemp(); init_tokens(data, data + '/secrets', ['R'])          # 시험용 임시 토큰(값은 읽지 않는다)
        env = dict(os.environ, PYTHONPATH=self.SERVER, PYTHONDONTWRITEBYTECODE='1')
        p = subprocess.Popen([sys.executable, '-B', '-m', 'fleet_server', 'serve', '--data-dir', data, '--port', '0', '--bind', '127.0.0.1', *flags],
                             env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            out, _ = p.communicate(timeout=3)
            return p.returncode, out
        except subprocess.TimeoutExpired:
            p.terminate(); p.communicate(timeout=5)
            return None, 'running'

    def test_both_profiles_need_the_explicit_flag(self):
        rc, out = self.serve('--onboard-locked-mapping', '--onboard-navigation')
        self.assertNotIn(rc, (None, 0), out); self.assertIn('mutually exclusive', out)

    def test_flag_needs_both_profiles(self):
        rc, out = self.serve('--onboard-profile-switching', '--onboard-navigation')
        self.assertNotIn(rc, (None, 0), out); self.assertIn('requires both', out)

    def test_flag_with_both_profiles_starts(self):
        rc, out = self.serve('--onboard-profile-switching', '--onboard-locked-mapping', '--onboard-navigation')
        self.assertIsNone(rc, out)


if __name__ == '__main__':
    unittest.main()
