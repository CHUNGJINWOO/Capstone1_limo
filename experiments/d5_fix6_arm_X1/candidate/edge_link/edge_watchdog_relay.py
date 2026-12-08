"""분산 Motion Watchdog — LIMO(Edge) 쪽 중계. 기존 Watchdog에 Central의 감독 증거를 **그대로** 전달한다.

입력:  /edge/supervision (central_net이 보냄: Central 브리지의 증거 + 이 노드가 준 echo_token)
출력(모두 LIMO 로컬에서 기존 Watchdog가 읽는 이름):
  /fleet/agent_heartbeat                          증거가 신선하고 Agent·Nav2 증거가 있을 때만. 없으면 **발행하지 않는다**(→ 0.3 s 뒤 정지)
  /navigate_to_pose/_action/status                Central Nav2의 활성 목표 목록
  /navigate_to_pose/_action/cancel_goal (서비스)  '전체 취소'만 Central로 전달하고 실제 응답을 돌려준다. 응답이 없으면 실패 코드
  /edge/supervision_token 20 Hz                   왕복 신선도 확인용 번호

서버 결속: 상태 증거는 (브리지 부팅, Central 상태 발행자 GID)에 묶는다. 브리지의 실제 수신 writer 확인 채널이 건강할 때만
(writer_channel_ok) 결속한다. 이 값은 서버 자체를 검증했다는 뜻이 아니다(상태를 받기 전의 서버 신원은 그래프 관측이다). 실린 상태는
그 GID의 writer가 실제로 보낸 것뿐이다. 또한 취소 응답은 **응답자 신원이 결속 서버와 같다고 확인된 것**만 재허가 증거로 전달한다. Humble 구성의
브리지는 응답자를 확인할 수 없어 responder=None을 보내므로, 현재 모든 취소 응답은 거부로 전달된다(정지 요청은 그대로 나간다).
결속이 바뀌면 상태 발행자를 **없애** Watchdog가 옛 관측을
버리게 한다. 늦은 증거는 같은 브리지 부팅이면 순번(seq)으로, 지나간 부팅이면 부팅 목록으로 거부한다. 새 서버를 SERVER_SETTLE_S 이상
지켜본 뒤에야 발행자를 다시 만든다.
이 0.5 s는 '관측을 다시 열어도 되는 조건'일 뿐 유휴 증명이 아니다. 유휴 판정은 Watchdog의 기존 절차(발행자 안정 시간 + 그 뒤의 빈
전체 취소 + 활성 목표 없음)가 한다. 이 노드는 상태를 지어내지 않고 옛 목표를 끝난 것으로 만들지 않는다.
이 노드에는 속도 발행자도, 목표를 만드는 기능도 없다. 스스로 '정상'을 만들어 내지 않는다: 모든 건강 신호는 방금 도착한
Central 증거 한 건에서만 나온다(타이머로 반복 발행하지 않는다).
신선도: 증거에 실린 echo_token을 이 노드가 **자기 단조 시계**로 언제 발행했는지 확인한다(MAX_ROUND_TRIP_S 이내). 번호가 낡았거나
seq가 되돌아가면 버린다 → 지연·재생된 증거로는 주행 허가가 유지되지 않는다. 토큰은 인증이 아니며, 송신자 제한은 DDS 접근 제어 몫이다.
"""
import json
import sys
import threading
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
SERVER_SETTLE_S = 0.5      # 새 서버의 보관 상태가 브리지에 도착할 시간(Watchdog status_settle_s 기본값과 같음)
RETIRED_KEPT = 64          # 늦은 증거를 거부할 지나간 브리지 부팅의 보관 수


class Relay(Node):
    def __init__(self):
        super().__init__('d5_edge_supervision')
        g = ReentrantCallbackGroup()
        self.token = 0
        self.token_sent = {}                  # 번호 → 발행 단조 시각
        self.last = None                      # (bridge_boot, seq)
        self.active_sent = None
        self.pending = {}                     # 취소 요청 id → (Future, 마감, 요청 때의 결속)
        self.stats = {'accepted': 0, 'stale_token': 0, 'replayed': 0, 'no_agent': 0, 'bad': 0, 'cancel_timeout': 0,
                      'late_boot': 0, 'reply_unbound': 0, 'reply_unverified': 0}
        self.token_pub = self.create_publisher(UInt64, '/edge/supervision_token', BE)
        self.hb_pub = self.create_publisher(String, '/fleet/agent_heartbeat', 10)
        # 속도 제한 동기(기존 Watchdog의 speed_clamp 입력). 발행자는 이 노드 하나(Watchdog 매개변수로 허용 이름 지정).
        self.speed_pub = self.create_publisher(String, '/fleet/speed_limit', 10)
        self.last_speed_seq = None
        self.binding = None          # (bridge_boot, Central 상태 발행자 GID). None = 결속 없음
        self.retired_boots = []      # 지나간 브리지 부팅(여기서 온 증거는 늦은 것으로 보고 거부)
        self.status_pub = None       # 현재 결속을 충분히 지켜봤을 때만 존재. 없으면 Watchdog에는 상태 증거가 없다
        self.bind_lock = threading.RLock()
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
        for rid, (fut, deadline, _) in list(self.pending.items()):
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
        verified = nav.get('writer_channel_ok') is True      # 없거나 거짓이면 서버에 결속하지 않는다(그래프 GID만으로는 부족)
        server = nav.get('server') if verified and isinstance(nav.get('server'), str) and nav.get('server') else None
        key = None if server is None else (boot, server)
        with self.bind_lock:
            if boot in self.retired_boots:
                self.stats['late_boot'] += 1
                return                       # 지나간 브리지의 늦은 증거: 상태·취소 응답·하트비트 모두 쓰지 않는다
            if self.last is not None and boot == self.last[0] and seq <= self.last[1]:
                self.stats['replayed'] += 1
                return
            if self.last is not None and boot != self.last[0]:
                self.retired_boots = (self.retired_boots + [self.last[0]])[-RETIRED_KEPT:]
            self.last = (boot, seq)
            mature = self._bind(key, nav.get('observed_s'))
            reply = d.get('cancel_reply')
            rid = reply.get('id') if isinstance(reply, dict) else None
            entry = self.pending.pop(rid, None) if isinstance(rid, str) else None    # tick의 시간초과 처리와 겹쳐도 한쪽만 가져간다
            if entry is not None:
                fut, _, asked = entry
                bound = key is not None and asked == key == self.binding and reply.get('server') == server
                proof = bound and reply.get('responder') == server
                if not bound:
                    self.stats['reply_unbound'] += 1
                elif not proof:
                    self.stats['reply_unverified'] += 1
                if not fut.done():
                    fut.set_result(reply if proof else None)      # None → ERROR_REJECTED: 유휴 증명으로 쓰이지 않는다
            if mature and nav.get('received') and active != self.active_sent:
                self._publish_status(active)
        agent = d.get('agent')
        if not isinstance(agent, dict) or not isinstance(agent.get('age_s'), (int, float)) or agent['age_s'] > MAX_AGENT_AGE_S \
                or not isinstance(agent.get('tasks_age_s'), (int, float)):
            self.stats['no_agent'] += 1
            return                                   # Agent 증거가 없으면 하트비트를 만들지 않는다
        healthy = agent.get('healthy') is True and nav.get('publishers') == 1 and nav.get('ready') is True and verified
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

    def _bind(self, key, observed_s):
        """결속이 바뀌면 옛 상태 발행자를 없앤다. 현재 결속을 충분히 지켜봤으면 발행자를 만들고 True. bind_lock을 쥐고 부른다."""
        if key != self.binding:
            if self.status_pub is not None:
                self.destroy_publisher(self.status_pub)      # 옛 서버의 보관 상태를 현재 증거로 남기지 않는다
                self.status_pub = None
            self.binding, self.active_sent = key, None
        mature = key is not None and type(observed_s) in (int, float) and observed_s >= SERVER_SETTLE_S
        if mature and self.status_pub is None:
            self.status_pub = self.create_publisher(GoalStatusArray, '/navigate_to_pose/_action/status', TL)
            self.active_sent = None
        return mature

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
        with self.bind_lock:
            self.pending[rid] = (fut, time.monotonic() + CANCEL_WAIT_S, self.binding if self.status_pub is not None else None)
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
