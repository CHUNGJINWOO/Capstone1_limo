"""[D8 연결 흐름] 웹 자동 맵핑(시작→일시정지→재개→정지→저장·UNVERIFIED 등록)에 이어 실시간 지도 클릭 이동과 취소를 한 사슬로.

실제: HTTP 처리기·Fleet·SQLite·Map Registry, 분산 Agent 어댑터 코드, Central 게이트 판정 코드(goal_gate_core).
모의: ROS 토픽(함수 호출), Edge·odometry·위치추정 값, 경로 계획(직선)과 Nav2의 실행·종료, 지도 저장 프로세스.
실제 ROS·Nav2·Gazebo·로봇이 아니다. 저장 지도 주행과 체크포인트 노드는 실행하지 않는다.
"""
import time
import json
import unittest
from types import SimpleNamespace as NS

import test_d5_v2_mapping_chain as chain
import test_d8_boundaries as boundaries
from goal_gate_core import Request

u = chain.proposal.u


class Connected(boundaries.SaveRegistration):
    """맵핑·저장 사슬에 목표 요청 경로를 더한 바탕(시험 메서드 없음)."""

    def setUp(self):
        self.started, self.nav_token, self.cancel_token = set(), None, None
        super().setUp()
        self.node.__dict__.update(req_pub=NS(publish=self.on_goal), ka_pub=NS(publish=self.on_keepalive))
        self.node.core.connected = True

    def report(self):
        core = getattr(getattr(self, 'node', None), 'core', None)
        if core is not None:
            core.last_state_ok_mono, core.lease = time.monotonic(), self.f.lease_view('R')
        reply = super().report()
        for command in reply['commands']:
            cid = command['command_id']
            if command['type'] == 'navigate_to_pose' and cid not in self.started:
                self.started.add(cid)
                self.node.start_navigate(command, lambda status, detail='', progress=None, cid=cid: self.ack(cid, status, detail))
        return reply

    # ---- 게이트의 목표 경로(goal_gate_node의 on_request·on_keepalive와 같은 호출) ----
    def on_goal(self, message):
        self.g.s = self.gate_input()
        self.run_actions(self.g.request(Request.parse(json.loads(message.data)), self.clock))

    def on_keepalive(self, message):
        data = json.loads(message.data)
        self.g.keep_alive(data['owner_id'], data.get('lease_epoch'), self.clock)

    def run_actions(self, actions):
        for action in actions:
            if action[0] == 'plan':                                  # 모의 계획: 현재 위치에서 목표까지 직선
                self.run_actions(self.g.on_path(action[1], True, u.path((0.5, 0.5), (action[2], action[3])), self.clock))
            elif action[0] == 'send_nav':
                self.nav_token = action[1]                           # 모의 Nav2가 받았다(종료는 nav_ends가 알린다)
            elif action[0] == 'cancel_nav':
                self.cancel_token = action[1]
            else:
                super().run_actions([action])

    def spin(self, until, tick=None, limit=120):
        for _ in range(limit):
            if tick:
                tick()
            self.step()
            if until():
                return
            time.sleep(0.05)                                         # Agent는 keepalive 뒤 0.3 s(실제 시계)에 목표를 보낸다
        self.fail('condition not reached; gate last_reject=%s' % self.g.last_reject)

    def nav_ends(self, status):
        token, self.nav_token, self.cancel_token = self.nav_token, None, None
        self.run_actions(self.g.on_nav_result(token, status, self.clock))
        self.step(3)


for _name in [n for n in dir(boundaries.SaveRegistration) if n.startswith('test_')]:
    setattr(Connected, _name, None)                                  # 저장 시험은 원래 파일에서만 돌린다


class WebFlow(Connected):
    def click(self, key):
        status, view = self.mission(key)
        self.assertEqual(status, 201, view)
        self.spin(lambda: self.status_of(view['mission_id']) == 'EXECUTING' and self.nav_token is not None)
        return view['mission_id']

    def test_mapping_save_then_click_drive_and_cancel(self):
        self.assertEqual(self.operate('arm')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.operate('mapping_start')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.mapping(), 'RUNNING')
        self.assertEqual(self.code(self.mission('during')), 'mapping_active')
        for request, waiting, done in (('mapping_pause', 'PAUSE_REQUESTED', 'PAUSED'), ('mapping_stop', 'STOP_REQUESTED', 'STOPPED')):
            self.still = False
            self.assertEqual(self.operate(request)[1]['status'], 'ACCEPTED', request)    # 접수는 정지 확인이 아니다
            self.assertEqual(self.mapping(), waiting)
            self.assertEqual(self.code(self.mission('unconfirmed-' + request)), 'mapping_active')
            self.still = True; self.step(7)
            self.assertEqual(self.mapping(), done)
            if done == 'PAUSED':
                self.assertEqual(self.operate('mapping_resume')[1]['status'], 'SUCCEEDED')
                self.assertEqual(self.mapping(), 'RUNNING')
        saved = self.save(floor_id=self.floor)[1]
        self.assertEqual(saved['status'], 'SUCCEEDED', saved)
        self.assertEqual([r['verification_status'] for r in self.versions()], ['UNVERIFIED'])
        # 실시간 지도의 그림 위에서 목표를 지정한다(저장 지도 선택 없음).
        self.upload_map()
        self.assertEqual(self.f.central_map_view('R')['state'], 'NONE')
        first = self.click('click-1')
        self.nav_ends('SUCCEEDED')
        self.assertEqual(self.status_of(first), 'SUCCEEDED')
        second = self.click('click-2')
        self.assertEqual(self.request('POST', f'/api/v1/missions/{second}/cancel', body={})[0], 202)
        self.assertNotEqual(self.status_of(second), 'CANCELED')                       # 접수는 취소 완료가 아니다
        self.spin(lambda: self.cancel_token is not None)
        self.nav_ends('CANCELED')
        final = self.f.mission(second)
        self.assertEqual((final['status'], final['cancel']['state']), ('CANCELED', 'CONFIRMED'))
        self.assertEqual(len(self.rows('commands', "type='navigate_to_pose'")), 2)


if __name__ == '__main__':
    unittest.main()
