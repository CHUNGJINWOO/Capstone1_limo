"""웹 맵핑 START/PAUSE/RESUME/SAVE/STOP과 목표 취소를 한 사슬로: 실제 HTTP 처리기·Fleet → Agent 어댑터 코드 → 실제 게이트 판정 코드.

모의 범위: ROS 통신(토픽을 함수 호출로 대신함), Edge·odom 상태, 지도 저장 프로세스(map_saver_cli는 실행하지 않고 결과 이벤트만 만든다).
D5_TREE 환경변수가 후보 트리(gate/, fleet_control/)를 가리켜야 한다.
"""
import json
import threading
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_d5_proposal_merged as proposal                      # rclpy 껍데기와 게이트·Agent 모듈 경로를 준비한다
import test_d5_web_contract as web

da, GoalGate = proposal.da, proposal.GoalGate


class Chain(web.Base):
    def setUp(self):
        super().setUp()
        replace = patch.object(da, 'String', lambda data='': NS(data=data)); replace.start(); self.addCleanup(replace.stop)
        self.g, self.clock, self.still, self.saved = GoalGate(), 100.0, True, []
        self.central.update(central_session='c1', map_id='slam-c1', map_version='live')
        self.edge.update(session_id='edge-7', boot_id='7', epoch=1)
        self.node = object.__new__(da.DistributedAgent)
        self.node.__dict__.update(lock=threading.RLock(), samples={}, events=[], active=None, cancel_acks=[], ops=[], core=None,
                                  pending_request=None, robot_id='R', ka_count=0, owner='fleet:R', last_tick=0.0,
                                  op_pub=NS(publish=self.on_operator), cancel_pub=NS(publish=self.on_cancel),
                                  req_pub=NS(publish=lambda m: None), ka_pub=NS(publish=lambda m: None))
        self.step()
        if self.f.lease_view('R') is None:             # [D17] 위의 Central·Edge 세대 교체는 재시작이다: 운영자가 다시 획득
            self.lease = self.f.lease_action('R', web.baseline.ADMIN, 'acquire', 120)
            self.step()

    def mission(self, key='k1', who='admin', **over):
        return super().mission(key, who, **dict({'map_id': 'slam-c1', 'map_version': 'live'}, **over))

    # ---- 게이트(실제 판정 코드) ----
    def gate_input(self):
        state = proposal.gate_state()
        state['motion'] = {'odom_age_s': 0.05, 'stationary_s': 2.0 if self.still else 0.0}
        return state

    def run_actions(self, actions):
        for action in actions:
            if action[0] == 'event':
                self.node.events.append(action[1])
            elif action[0] == 'result':
                self.node.on_result(NS(data=json.dumps({'request_id': action[1], 'outcome': action[2], 'code': action[3]})))

    def on_operator(self, message):                              # goal_gate_node.on_operator의 분기와 같은 호출
        d = json.loads(message.data)
        self.g.s = self.gate_input()
        if d['op'] == 'arm':
            self.run_actions(self.g.arm_request(d.get('operator', 'x'), d.get('central_session'), self.clock))
        elif d['op'] == 'disarm':
            self.run_actions(self.g.disarm('OPERATOR_DISARM', self.clock))
        elif d['op'] == 'mapping':
            self.run_actions(self.g.mapping_op(d.get('action'), self.clock))
        elif d['op'] == 'save':
            problem = self.g.save_allowed()
            if problem:
                self.run_actions([('event', {'type': 'save_rejected', 'code': problem})])
            else:
                self.saved.append(d['name'])
                self.run_actions([('event', {'type': 'save_result', 'ok': True, 'path': d['name']})])

    def on_cancel(self, message):
        self.run_actions(self.g.cancel(json.loads(message.data)['request_id'], 'USER_CANCEL', self.clock))

    # ---- 한 주기: 게이트 갱신 → Agent 보고 → 명령 처리 → Agent tick ----
    def step(self, n=1):
        for _ in range(n):
            self.clock += 0.2
            self.run_actions(self.g.update(self.gate_input(), self.clock))
            snap = self.g.snapshot()
            snap['motion'] = self.g.s.get('motion')
            self.node.samples['gate'] = (time.monotonic(), snap)
            self.gate = {k: snap[k] for k in ('state', 'armed', 'arm_id', 'mapping', 'block_reasons', 'drive_authority', 'active')}
            for command in self.report()['commands']:
                cid = command['command_id']
                ack = lambda status, detail='', progress=None, cid=cid: self.ack(cid, status, detail)
                if command['type'] == 'distributed_op':
                    self.node.distributed_command(command, ack)
                elif command['type'] == 'cancel_mission':
                    self.node.cancel_mission(command, ack)
            self.node.tick()

    def operate(self, op, **over):
        status, body = self.op(op, **over)
        if status != 202:
            return status, body
        self.step(7)                                                        # 모의 시계 1.4 s
        return status, self.request('GET', f"/api/v1/robots/R/distributed-op/{body['command_id']}")[1]

    def mapping(self):
        self.step()
        return self.f.robot_view(self.f.robots['R'])['distributed']['goal_gate']['mapping']


class MappingControls(Chain):
    def test_start_pause_save_resume_stop(self):
        self.assertEqual(self.operate('arm')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.operate('mapping_start')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.mapping(), 'RUNNING')
        self.assertEqual(self.code(self.mission()), 'mapping_active')
        # 맵핑 중 SAVE는 게이트가 거부한다.
        result = self.operate('save', name='floor_a')[1]
        self.assertEqual(result['status'], 'FAILED'); self.assertIn('MAPPING_NOT_PAUSED', result['detail'])
        self.still = False
        pause = self.operate('mapping_pause')[1]
        self.assertEqual(pause['status'], 'ACCEPTED')                       # 정지 증거 전에는 성공이 아니다
        self.assertEqual(self.mapping(), 'PAUSE_REQUESTED')
        self.still = True; self.step(7)
        self.assertEqual(self.mapping(), 'PAUSED')
        self.assertEqual(self.code(self.mission()), 'mapping_active')       # PAUSED도 이동 차단(V1)
        self.assertEqual(self.operate('save', name='floor_a')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.saved, ['floor_a'])
        self.assertEqual(self.operate('mapping_resume')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.operate('mapping_stop')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.mapping(), 'STOPPED')
        self.assertEqual(self.mission()[0], 201)

    def test_disarm_during_mapping_stops_it_and_blocks_resume(self):
        self.operate('arm'); self.operate('mapping_start')
        self.assertEqual(self.operate('disarm')[1]['status'], 'SUCCEEDED')
        self.step(7)
        self.assertEqual(self.mapping(), 'PAUSED')
        self.assertEqual(self.code(self.op('mapping_resume')), 'drive_blocked')

    def test_start_without_arm_never_reaches_gate(self):
        self.assertEqual(self.code(self.op('mapping_start')), 'drive_blocked')
        self.assertEqual(self.mapping(), 'IDLE')


class GoalCancel(Chain):
    def test_cancel_before_gate_request_is_confirmed_canceled(self):
        self.operate('arm')
        status, view = self.mission()
        self.assertEqual(status, 201, view)
        command = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'][0]
        self.node.start_navigate(command, lambda s, d='', p=None: self.ack(command['command_id'], s, d))
        self.assertEqual(self.request('POST', f"/api/v1/missions/{view['mission_id']}/cancel", body={})[0], 202)
        self.step(2)
        final = self.f.mission(view['mission_id'])
        self.assertEqual((final['status'], final['cancel']['state']), ('CANCELED', 'CONFIRMED'))


if __name__ == '__main__':
    unittest.main()
