"""[D8 RMF 연결] RMF 어댑터(MissionRunner·MissionClient)를 실제 Fleet HTTP 서버와 모의 Agent·게이트에 잇는다: 완료 1건, RMF 취소
1건, 웹(admin) 취소 뒤 재실행 없음.

실제: MissionRunner·MissionClient, loopback HTTP 서버·토큰 권한(임시 시험 계정), Fleet, Agent 어댑터 코드, 게이트 판정 코드.
모의: ROS·Edge·Nav2(test_d8_connected_flow와 같음). **Open-RMF core·Easy Full Control은 실행하지 않으므로 Open-RMF 통합 확인이 아니다.**
"""
import tempfile
import threading
import unittest
from pathlib import Path

import test_d5_web_contract as web
import test_d8_connected_flow as flow
from fleet_server.auth import Auth, init_tokens
from fleet_server.http_api import Servers
from limo_rmf_adapter.mission_client import MissionClient
from limo_rmf_adapter.runner import MissionRunner


class Callbacks:
    def __init__(self):
        self.finished = []

    def progress(self, gen, idx, remaining_s):
        pass

    def done(self, gen, ok, reason):
        self.finished.append((gen, ok, reason))


class RmfFlow(flow.Connected):
    def setUp(self):
        super().setUp()
        self.f.lease_action('R', web.baseline.ADMIN, 'release', None)
        folder = tempfile.TemporaryDirectory(); self.addCleanup(folder.cleanup)
        root = Path(folder.name)
        init_tokens(str(root), str(root / 'secrets'), ['R'])                          # 임시 시험 계정
        server = Servers(self.f, Auth(str(root)), ['127.0.0.1'], 0, map_registry=self.fixture.reg)
        thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start()
        self.addCleanup(thread.join, 3); self.addCleanup(server.stop_evt.set)
        base = 'http://127.0.0.1:%d' % server.srvs[0].server_address[1]
        self.admin = MissionClient(base, str(root / 'secrets' / 'admin.token'))
        lease = self.admin._req('POST', '/robots/R/lock', {'action': 'acquire', 'assign_rmf': True, 'ttl_s': 120})[1]
        self.assertEqual(lease['owner'], 'rmf-R', lease)
        self.lease = lease                                                            # [D16 A] 지정 Lease에 대한 승인
        self.assertEqual(self.operate('arm')[1]['status'], 'SUCCEEDED')               # 주행 승인은 관리자가 한다
        self.runner = MissionRunner(MissionClient(base, str(root / 'secrets' / 'rmf-R.token')), 'R', str(root / 'runner.json'),
                                    log=lambda s: None, poll_s=0.05, expected_map=('slam-c1', 'live'))
        self.spin(lambda: self.runner.snapshot()['link'] == 'OK' and self.runner.lease_ok(), self.runner._tick)

    def missions(self):
        return self.rows('missions')

    def go(self):
        callbacks = Callbacks()
        self.runner.follow_path([(1.0, 0.5, 0.0)], callbacks)
        self.assertEqual(callbacks.finished, [], 'path refused before submission')
        self.spin(lambda: self.nav_token is not None and (self.runner.snapshot()['active'] or {}).get('status') == 'EXECUTING', self.runner._tick)
        return callbacks, self.runner.snapshot()['active']['mission_id']

    def settle(self, mission_id, status):
        self.spin(lambda: self.runner.snapshot()['active'] is None, self.runner._tick)
        self.assertEqual(self.status_of(mission_id), status)

    def test_complete_then_rmf_cancel(self):
        callbacks, mission = self.go()
        self.nav_ends('SUCCEEDED')
        self.settle(mission, 'SUCCEEDED')
        self.assertEqual([ok for _, ok, _ in callbacks.finished], [True])
        callbacks, second = self.go()
        self.runner.stop()
        self.spin(lambda: self.cancel_token is not None, self.runner._tick)
        self.assertNotEqual(self.status_of(second), 'CANCELED')
        self.nav_ends('CANCELED')
        self.settle(second, 'CANCELED')
        self.assertEqual(len(self.missions()), 2)

    def test_web_cancel_is_reported_to_rmf_and_not_run_again(self):
        callbacks, mission = self.go()
        self.admin.cancel_mission(mission, 'web-cancel-1')
        self.spin(lambda: self.cancel_token is not None, self.runner._tick)
        self.nav_ends('CANCELED')
        self.settle(mission, 'CANCELED')
        for _ in range(30):
            self.runner._tick(); self.step()
        self.assertEqual([ok for _, ok, _ in callbacks.finished], [False])
        self.assertEqual((len(self.missions()), len(self.rows('commands', "type='navigate_to_pose'"))), (1, 1))


if __name__ == '__main__':
    unittest.main()
