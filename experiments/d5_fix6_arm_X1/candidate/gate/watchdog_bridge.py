"""분산 Motion Watchdog — Central(노트북) 쪽 브리지.

기존 Motion Watchdog(fleet_motion_watchdog, 수정 없음)는 LIMO에서 돈다. 그것이 요구하는 증거는 원래 같은 ROS 그래프에 있었다:
  (1) Agent 하트비트(건강·제어 루프 나이·Agent가 소유한 목표 UUID)
  (2) NavigateToPose 액션의 status 발행자(정확히 1개)와 활성 목표
  (3) cancel-all 서비스의 실제 응답(재허가 전 '유휴 증명')
분산 배치에서는 셋 다 노트북에 있다. 이 노드는 그 **실제 값**을 모아 한 메시지로 만들 뿐, 값을 지어내지 않는다.
받지 못한 항목은 비워 보내고, LIMO 쪽 중계는 빈 항목을 건강하다고 해석하지 않는다.

  구독: /d5/fleet/heartbeat(Fleet 어댑터), /d5/gate/status, /d5/wd/cancel_request
  Nav2 상태: 직접 구독하지 않고, 실제 수신 writer GID를 함께 주는 수신부(nav_status_source.py)의 기록만 쓴다
  발행: /d5/wd/supervision 20 Hz → central_local → IPC → central_net → 링크
  호출: /d5/nav2/navigate_to_pose/_action/cancel_goal (전체 취소만. 목표를 만들거나 보내는 기능은 없다)
시간은 모두 노트북 단조 시계로 잰 '나이'[s]로 보낸다(LIMO와의 벽시계 동기에 의존하지 않는다).
서버 결속: 현재 서버는 그래프의 상태 발행자(정확히 1개)이고, 상태는 **그 GID의 writer가 실제로 보낸 것으로 수신부가 확인한 기록**만
싣는다. 수신부가 없거나 멈추면 상태 증거가 없다(writer_channel_ok=False). 서버가 바뀌면 세대를 올리고 옛 서버의 상태를 버리며, 취소
client를 새로 만들어 옛 세대의 늦은 응답은 버린다. 취소 요청은 신원과 관계없이 늘 Nav2에 전달한다(정지 경로).
**취소 응답의 응답자는 확인할 수 없다**: Humble의 서비스 응답 메타데이터(rmw_request_id_t.writer_guid)는 요청자를 가리키며 응답한
서버의 신원을 주지 않는다. 그래서 응답에는 responder=None이 실리고, 중계는 이를 재허가 증거로 쓰지 않는다. GID는 인증이 아니다.
"""
import json
import os
import sys
import time
import uuid
from pathlib import Path

import rclpy
from action_msgs.srv import CancelGoal
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_status_source                                     # noqa: E402

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATUS = '/d5/nav2/navigate_to_pose/_action/status'
CANCEL = '/d5/nav2/navigate_to_pose/_action/cancel_goal'
WRITERS_KEPT = 8                   # 상태를 기억할 writer 수(서버 교체 직전·직후의 순서 뒤바뀜 대비)
REPLY_KEEP_S = 1.0                 # 취소 응답은 손실에 대비해 이 시간 동안 반복해서 싣는다


class Bridge(Node):
    def __init__(self):
        super().__init__('d5_watchdog_bridge')
        self.boot = uuid.uuid4().hex[:12]
        self.seq = 0
        self.agent = None          # (수신 단조 시각, dict)
        self.gate = None
        self.nav = None            # 활성 목표 목록. None = status를 한 번도 받지 못함
        self.reply = None          # (만든 시각, dict)
        self.seen_req = set()
        self.speed = None          # (수신 단조 시각, Agent의 /fleet/speed_limit dict)
        self.create_subscription(String, '/d5/fleet/heartbeat', self.on_agent, 1)
        self.create_subscription(String, '/d5/gate/status', self.on_gate, TL)
        self.server = None         # 지금의 Central Nav2 상태 발행자 GID. None = 식별되지 않음
        self.server_since = None   # 그 서버를 보기 시작한 단조 시각
        self.generation = 0        # 서버 신원이 바뀔 때마다 증가. 옛 세대의 취소 응답은 버린다
        self.late_replies = 0
        self.writers = {}          # 실제 writer GID → 그 writer의 마지막 활성 목표 목록
        self.source = nav_status_source.WriterStatusSource(nav_status_source.WriterStatusSource.command_from_env(os.environ))
        if self.source.fault:
            self.get_logger().error('Nav2 상태의 writer를 확인할 수 없음: %s' % self.source.fault)
        self.create_subscription(String, '/d5/wd/cancel_request', self.on_cancel_request, 4)
        self.create_subscription(String, '/fleet/speed_limit', self.on_speed, 4)
        self.pub = self.create_publisher(String, '/d5/wd/supervision', 1)
        self.cancel = self.create_client(CancelGoal, CANCEL)         # 정지 경로: 서버가 바뀌어도 유지
        self.proof_cancel = self.create_client(CancelGoal, CANCEL)   # 현재 서버 세대의 응답만 받는다(바뀌면 새로 만든다)
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=steady)

    @staticmethod
    def _json(m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return None
        return d if isinstance(d, dict) else None

    def on_agent(self, m):
        d = self._json(m)
        if d is not None:
            self.agent = (time.monotonic(), d)

    def on_gate(self, m):
        d = self._json(m)
        if d is not None:
            self.gate = (time.monotonic(), d)

    def on_speed(self, m):
        d = self._json(m)
        if d is not None:
            self.speed = (time.monotonic(), d)

    def update_status(self, now):
        """수신부의 기록을 writer별로 모으고, 지금 서버의 writer가 보낸 것만 현재 상태로 쓴다. 채널이 건강하지 않으면 상태 없음."""
        for record in self.source.drain():
            self.writers.pop(record['writer'], None)
            self.writers[record['writer']] = record['active']
            while len(self.writers) > WRITERS_KEPT:
                self.writers.pop(next(iter(self.writers)))
        usable = self.server is not None and self.source.healthy(now)
        active = self.writers.get(self.server) if usable else None
        self.nav = None if active is None else active[:8]
        return usable

    def responder_identity(self, future):
        """취소 응답을 보낸 서버의 신원. Humble의 rclpy·rmw 응답에는 없다 → 항상 None(검증되지 않음)."""
        return None

    def current_server(self):
        """상태 발행자가 정확히 1개이고 GID가 읽히면 그 값(16진), 아니면 None."""
        try:
            gids = [bytes(i.endpoint_gid) for i in self.get_publishers_info_by_topic(STATUS)]
        except Exception:
            return None
        return gids[0].hex() if len(gids) == 1 and any(gids[0]) else None

    def observe_server(self, now):
        """서버가 바뀌면 이전 상태·취소 응답을 버리고 새 구독을 만들어 지금 서버의 보관 상태만 다시 받는다."""
        gid = self.current_server()
        if gid == self.server:
            return
        self.server, self.server_since = gid, (None if gid is None else now)
        self.generation += 1
        self.nav, self.reply = None, None
        if gid is not None:                # 다른 writer가 서버가 됐으면 옛 writer의 상태는 버린다(신원 상실만으로는 버리지 않음)
            self.writers = {k: v for k, v in self.writers.items() if k == gid}
        old, self.proof_cancel = self.proof_cancel, self.create_client(CancelGoal, CANCEL)
        self.destroy_client(old)

    def on_cancel_request(self, m):
        d = self._json(m)
        rid = d and d.get('id')
        if not isinstance(rid, str) or rid in self.seen_req:
            return
        current = self.proof_cancel.service_is_ready()      # 새 client가 아직 준비 전이어도 정지 요청은 옛 경로로 보낸다
        client = self.proof_cancel if current else self.cancel
        if not client.service_is_ready():
            return                                    # 서비스가 없으면 응답하지 않는다 → LIMO는 증명 실패로 본다
        self.seen_req = {rid} if len(self.seen_req) > 200 else self.seen_req | {rid}
        server = self.current_server()
        server = server if current and server == self.server else None
        generation = self.generation
        fut = client.call_async(CancelGoal.Request())          # 0 UUID·0 stamp = 모든 목표 취소(서버 신원과 무관하게 보낸다)

        def done(f):
            if generation != self.generation:          # 서버가 바뀐 뒤 도착한 응답은 싣지 않는다
                self.late_replies += 1
                return
            r = f.result()
            if r is not None:
                bound = server if server is not None and server == self.server and server == self.current_server() else None
                self.reply = (time.monotonic(), {'id': rid, 'server': bound,
                                                 'responder': None if bound is None else self.responder_identity(f),
                                                 'return_code': int(r.return_code),
                                                 'goals_canceling': [bytes(g.goal_id.uuid).hex() for g in r.goals_canceling][:8]})
        fut.add_done_callback(done)

    def tick(self):
        now = time.monotonic()
        self.observe_server(now)
        verified = self.update_status(now)
        self.seq += 1
        d = {'bridge_boot': self.boot, 'seq': self.seq, 'agent': None, 'goal_uuids': [], 'cancel_reply': None,
             'nav': {'publishers': self.count_publishers(STATUS), 'ready': self.cancel.service_is_ready(),
                     'received': self.nav is not None, 'active': self.nav or [], 'server': self.server,
                     'writer_channel_ok': verified, 'source_fault': self.source.fault, 'late_replies': self.late_replies,
                     'observed_s': None if self.server_since is None else round(now - self.server_since, 3)}}
        if self.agent is not None:
            d['agent'] = {**{k: self.agent[1].get(k) for k in ('boot_id', 'healthy', 'tasks_age_s', 'reason')},
                          'age_s': round(now - self.agent[0], 3)}
        # 게이트 상태가 낡으면 목표 선언을 비운다: 선언되지 않은 활성 목표는 Watchdog가 외부 목표로 판정해 정지한다.
        if self.gate is not None and now - self.gate[0] <= 0.6:
            d['goal_uuids'] = [u for u in (self.gate[1].get('owned_nav_goals') or []) if isinstance(u, str)][-12:]
        # 속도 제한 동기는 받은 직후의 것만 싣는다(낡은 값을 반복하면 Watchdog가 동기 상실을 알 수 없다).
        if self.speed is not None and now - self.speed[0] <= 0.25:
            d['speed_limit'] = self.speed[1]
        if self.reply is not None and now - self.reply[0] <= REPLY_KEEP_S:
            d['cancel_reply'] = self.reply[1]
        self.pub.publish(String(data=json.dumps(d)))


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.source.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
