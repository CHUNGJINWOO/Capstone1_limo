"""확인용 탐침(새 기능 아님): 불확실 임무를 RMF 어댑터가 취소하려 할 때 취소 명령이 몇 번 생기는지 센다.

실제 Fleet 서버 코드 + 실제 MissionRunner를 소켓 없이 잇고, 모의 Agent는 취소에 NOTHING_TO_CANCEL로 답한다(D5 Agent의 실제 분기).
후보 폴더를 바꿔 가며 실행한다. ROS·RMF 런타임은 쓰지 않는다.
"""
import tempfile
import time
import unittest
from pathlib import Path

import test_phase5_guide as baseline
import test_d5_followup as follow
from limo_rmf_adapter.runner import MissionRunner


class Recancel(follow.Uncertain):
    def test_count_cancel_commands_for_one_uncertain_mission(self):
        self.f.lease_action('R', baseline.ADMIN, 'release', None)
        _, lease = self.request('POST', '/api/v1/robots/R/lock', body={'action': 'acquire', 'assign_rmf': True, 'ttl_s': 120})
        _, view = self.request('POST', '/api/v1/missions', 'rmf', self.mission_body('rmf:probe', principal_lease=lease))
        command = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'][0]
        self.ack(command['command_id'], 'EXECUTING')
        self.ack(command['command_id'], 'RECONCILIATION_REQUIRED', 'central session changed')
        self.f.reconcile('R', 'a1', {}, dict(self.execution)); self.report()
        server, mission_id = self.f, view['mission_id']

        class Client:                      # MissionClient 와 같은 메서드, 전송 대신 서버 함수를 직접 부른다
            def get_mission(self, mid): return server.mission(mid)
            def cancel_mission(self, mid, request_id=None): return server.cancel_mission(mid, 'rmf-R', request_id=request_id)

        with tempfile.TemporaryDirectory() as tmp:
            runner = MissionRunner(Client(), 'R', str(Path(tmp) / 's.json'), log=lambda m: None)
            runner.orphans = {mission_id}           # 어댑터 재시작 뒤 이전 임무를 정리하는 경로
            statuses = []
            for _ in range(20):
                runner._cancel_orphans()
                for c in self.report()['commands']:
                    if c['type'] == 'cancel_mission':
                        self.ack(c['command_id'], 'REJECTED', 'NOTHING_TO_CANCEL: no tracked goal for this mission')
                statuses.append(server.mission(mission_id)['status'])
        n = len(self.rows('commands', "type='cancel_mission'"))
        print(f'\nPROBE cancel_commands={n} over 20 adapter ticks | last_status={statuses[-1]} | distinct={sorted(set(statuses))}')


if __name__ == '__main__':
    unittest.main()
