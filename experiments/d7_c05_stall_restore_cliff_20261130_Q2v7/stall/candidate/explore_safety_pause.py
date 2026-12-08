#!/usr/bin/env python3
"""안전 래치·fail-safe가 걸리면 Frontier 탐색을 '일시정지'시키는 단일 호스트 시뮬 보조 노드.

왜(z1, 2026-11-30): Safety Gate가 STALL을 래치해 /cmd_vel을 0으로 막아도 Nav2와 explore_lite는 모르고 새 목표를 계속 보내
  'Failed to make progress' 중단을 5~6 s마다 반복했고, 탐색기가 도달 가능한 Frontier를 실패로 처리할 수 있었다.
  (분산 구성에는 목표 게이트가 같은 일을 한다: 안전 차단 → 승인 해제 → explore 정지. 이 노드는 그 연결이 없는 단일 호스트용.)

안전 계약: **정지 방향으로만** 동작한다. explore/resume에는 False만 발행하며 True(재개)는 어떤 경우에도 발행하지 않는다.
  래치 해제·속도·Nav2 목표는 건드리지 않는다. 재개는 운영자가 래치를 풀고 직접 explore/resume True를 보내야 한다.
입력: /stall_detector/status_json (String JSON, state). 출력: explore/resume (Bool False), 상태 전이 로그.
"""
import json

BLOCKING = ('STALL_LATCHED', 'FAILSAFE_SENSOR_TIMEOUT', 'FAILSAFE_ICP_DEGRADED', 'RECOVERING_REVERSE')
REPEATS = 3                                # volatile 구독 유실에 대비한 반복 횟수(전이 1회당)


class PauseLogic:
    """ROS 없는 판정부: 차단 상태로 '들어갈 때'(또는 다른 차단 상태로 바뀔 때) False를 REPEATS번 보내라고 알려 준다."""

    def __init__(self):
        self.blocked_state = None
        self.pending = 0
        self.pauses = 0

    def on_status(self, text: str) -> None:
        try:
            state = json.loads(text)['state']
        except (ValueError, KeyError, TypeError):
            return                                                  # 해석 못 하는 메시지로는 아무것도 바꾸지 않는다
        if state in BLOCKING:
            if state != self.blocked_state:
                self.blocked_state, self.pending = state, REPEATS
                self.pauses += 1
        else:
            self.blocked_state = None                               # 해제돼도 재개 신호는 보내지 않는다

    def next_publish(self) -> bool:
        """타이머마다 호출. True면 이번에 False를 한 번 발행한다(해제 뒤에도 남은 반복은 마저 보낸다)."""
        if self.pending <= 0:
            return False
        self.pending -= 1
        return True


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import Bool, String

    class ExploreSafetyPause(Node):
        def __init__(self):
            super().__init__('explore_safety_pause')
            self.logic = PauseLogic()
            self.pub = self.create_publisher(Bool, 'explore/resume', 10)
            self.create_subscription(String, '/stall_detector/status_json', self.on_status, 10)
            self.create_timer(0.3, self.tick)

        def on_status(self, msg):
            before = self.logic.pauses
            self.logic.on_status(msg.data)
            if self.logic.pauses != before:
                self.get_logger().warn('안전 차단(%s): 탐색 일시정지 요청. 재개는 운영자만.' % self.logic.blocked_state)

        def tick(self):
            if self.logic.next_publish():
                self.pub.publish(Bool(data=False))

    rclpy.init()
    node = ExploreSafetyPause()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
