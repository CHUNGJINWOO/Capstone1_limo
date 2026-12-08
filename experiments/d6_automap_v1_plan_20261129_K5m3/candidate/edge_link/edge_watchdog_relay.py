"""분산 Motion Watchdog — LIMO(Edge) 쪽 중계. 기존 Watchdog에 Central의 감독 증거를 **그대로** 전달한다.

입력:  /edge/supervision (central_net이 보냄: Central 브리지의 증거 + 이 노드가 준 echo_token)
출력(모두 LIMO 로컬에서 기존 Watchdog가 읽는 이름):
  /fleet/agent_heartbeat                          증거가 신선하고 Agent·Nav2 증거가 있을 때만. 없으면 **발행하지 않는다**(→ 0.3 s 뒤 정지)
  /navigate_to_pose/_action/status                Central Nav2의 활성 목표 목록
  /navigate_to_pose/_action/cancel_goal (서비스)  '전체 취소'만 Central로 전달하고 실제 응답을 돌려준다. 응답이 없으면 실패 코드
  /edge/supervision_token 20 Hz                   왕복 신선도 확인용 번호

이 노드에는 속도 발행자도, 목표를 만드는 기능도 없다. 스스로 '정상'을 만들어 내지 않는다: 모든 건강 신호는 방금 도착한
Central 증거 한 건에서만 나온다(타이머로 반복 발행하지 않는다).
신선도: 증거에 실린 echo_token을 이 노드가 **자기 단조 시계**로 언제 발행했는지 확인한다(MAX_ROUND_TRIP_S 이내). 번호가 낡았거나
seq가 되돌아가면 버린다 → 지연·재생된 증거로는 주행 허가가 유지되지 않는다. 토큰은 인증이 아니며, 송신자 제한은 DDS 접근 제어 몫이다.
"""
import json
import sys
import time
import uuid
from pathlib import Path

import rclpy
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from std_msgs.msg import String, UInt64
from unique_identifier_msgs.msg import UUID

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BE = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
MAX_ROUND_TRIP_S = 0.3     # 기존 Watchdog의 heartbeat_timeout_s와 같은 값: 이보다 늦은 증거는 어차피 정상으로 볼 수 없다
MAX_AGENT_AGE_S = 0.3      # Central에서 잰 Agent 하트비트 나이 한도(같은 근거)
CANCEL_WAIT_S = 1.5        # Watchdog의 cancel_response_timeout_s(2.0)보다 짧게 끝내 실패를 명확히 돌려준다


class Relay(Node):
    def __init__(self):
        super().__init__('d5_edge_supervision')
        g = ReentrantCallbackGroup()
        self.token = 0
        self.token_sent = {}                  # 번호 → 발행 단조 시각
        self.last = None                      # (bridge_boot, seq)
        self.active_sent = None
        self.pending = {}                     # 취소 요청 id → (Future, 마감)
        self.stats = {'accepted': 0, 'stale_token': 0, 'replayed': 0, 'no_agent': 0, 'bad': 0, 'cancel_timeout': 0}
        self.token_pub = self.create_publisher(UInt64, '/edge/supervision_token', BE)
        self.hb_pub = self.create_publisher(String, '/fleet/agent_heartbeat', 10)
        # 속도 제한 동기(기존 Watchdog의 speed_clamp 입력). 발행자는 이 노드 하나(Watchdog 매개변수로 허용 이름 지정).
        self.speed_pub = self.create_publisher(String, '/fleet/speed_limit', 10)
        self.last_speed_seq = None
        self.status_pub = self.create_publisher(GoalStatusArray, '/navigate_to_pose/_action/status', TL)
        self.cancel_pub = self.create_publisher(String, '/edge/cancel_request', 4)
        self.diag_pub = self.create_publisher(String, '/edge/supervision_status', 1)
        self.create_subscription(String, '/edge/supervision', self.on_supervision, BE, callback_group=g)
        self.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', self.on_cancel, callback_group=g)
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=steady, callback_group=g)

    def tick(self):
        now = time.monotonic()
        self.token += 1
        self.token_sent[self.token] = now
        self.token_sent = {k: t for k, t in self.token_sent.items() if now - t <= 1.0}
        self.token_pub.publish(UInt64(data=self.token))
        for rid, (fut, deadline) in list(self.pending.items()):
            if now >= deadline:
                self.pending.pop(rid, None)
                self.stats['cancel_timeout'] += 1
                if not fut.done():
                    fut.set_result(None)
        if self.token % 20 == 0:
            self.diag_pub.publish(String(data=json.dumps(self.stats)))

    def on_supervision(self, m):
        now = time.monotonic()
        try:
            d = json.loads(m.data)
            boot, seq, echo, nav = str(d['bridge_boot']), int(d['seq']), int(d['echo_token']), d['nav']
            active = [(str(u), int(s)) for u, s in nav['active']]
        except (ValueError, KeyError, TypeError):
            self.stats['bad'] += 1
            return
        sent = self.token_sent.get(echo)
        if sent is None or now - sent > MAX_ROUND_TRIP_S:
            self.stats['stale_token'] += 1
            return
        if self.last is not None and boot == self.last[0] and seq <= self.last[1]:
            self.stats['replayed'] += 1
            return
        self.last = (boot, seq)
        reply = d.get('cancel_reply')
        if isinstance(reply, dict) and reply.get('id') in self.pending:
            fut, _ = self.pending.pop(reply['id'])
            if not fut.done():
                fut.set_result(reply)
        if nav.get('received') and active != self.active_sent:
            self._publish_status(active)
        agent = d.get('agent')
        if not isinstance(agent, dict) or not isinstance(agent.get('age_s'), (int, float)) or agent['age_s'] > MAX_AGENT_AGE_S \
                or not isinstance(agent.get('tasks_age_s'), (int, float)):
            self.stats['no_agent'] += 1
            return                                   # Agent 증거가 없으면 하트비트를 만들지 않는다
        healthy = agent.get('healthy') is True and nav.get('publishers') == 1 and nav.get('ready') is True
        self.hb_pub.publish(String(data=json.dumps({
            # 어느 한쪽(Agent·브리지)이 재시작해도 Watchdog가 새 부팅으로 보고 재무장 절차를 다시 밟게 한다.
            'boot_id': '%s:%s' % (agent.get('boot_id'), boot), 'healthy': healthy,
            'tasks_age_s': round(float(agent['tasks_age_s']) + float(agent['age_s']), 3),
            'goal_uuids': [u for u in d.get('goal_uuids', []) if isinstance(u, str)]})))
        self.stats['accepted'] += 1
        sl = d.get('speed_limit')
        if isinstance(sl, dict) and sl.get('agent_boot_id') == agent.get('boot_id') and sl.get('seq') != self.last_speed_seq:
            self.last_speed_seq = sl.get('seq')
            # Watchdog는 하트비트의 boot_id와 같은 값만 받는다 → 하트비트와 같은 합성 boot_id로 바꿔 전달한다(값은 그대로).
            self.speed_pub.publish(String(data=json.dumps({**sl, 'agent_boot_id': '%s:%s' % (agent.get('boot_id'), boot)})))

    def _publish_status(self, active):
        msg = GoalStatusArray()
        try:
            for u, s in active:
                st = GoalStatus(status=s)
                st.goal_info = GoalInfo(goal_id=UUID(uuid=list(bytes.fromhex(u))))
                msg.status_list.append(st)
        except (ValueError, AssertionError):
            self.stats['bad'] += 1
            return
        self.status_pub.publish(msg)
        self.active_sent = active

    async def on_cancel(self, request, response):
        # 특정 목표 취소는 받지 않는다(Watchdog는 전체 취소만 쓴다). 거부 = 유휴 증명 없음.
        if any(request.goal_info.goal_id.uuid) or request.goal_info.stamp.sec or request.goal_info.stamp.nanosec:
            response.return_code = CancelGoal.Response.ERROR_REJECTED
            return response
        rid = uuid.uuid4().hex[:16]
        fut = Future(executor=self.executor)
        self.pending[rid] = (fut, time.monotonic() + CANCEL_WAIT_S)
        self.cancel_pub.publish(String(data=json.dumps({'id': rid})))
        reply = await fut
        if reply is None:
            response.return_code = CancelGoal.Response.ERROR_REJECTED
            return response
        response.return_code = int(reply.get('return_code', CancelGoal.Response.ERROR_REJECTED))
        try:
            response.goals_canceling = [GoalInfo(goal_id=UUID(uuid=list(bytes.fromhex(u)))) for u in reply.get('goals_canceling', [])]
        except (ValueError, AssertionError):
            response.return_code = CancelGoal.Response.ERROR_REJECTED
        return response


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import argparse
    import deploy_guard
    import startup_guard
    ap = argparse.ArgumentParser(add_help=False)
    deploy_guard.add_argument(ap)
    a, rest = ap.parse_known_args()
    # D6-HOOK-1: 시험용 시작 멈춤(D5_TEST_STARTUP_STALL)은 이 검사를 통과한 시험 프로파일에서만 동작한다.
    deploy_guard.enforce('edge_relay', a.deploy_profile, {})
    startup_guard.arm('edge_relay')
    rclpy.init(args=[sys.argv[0]] + rest)
    node = Relay()
    startup_guard.stage('participant')          # 참가자·통신 객체 생성 완료(멈춤 주입 시험의 지점이기도 하다)
    startup_guard.ready()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
