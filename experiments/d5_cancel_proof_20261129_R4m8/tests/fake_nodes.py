"""격리 시험용 대역 서버(실제 Nav2 아님). 사용: fake_nodes.py <모드> <표시> [지연 s]

모드
  action         rclpy ActionServer(내장 status·cancel·result). 목표는 취소될 때까지 실행 중
  status         status 발행자만(빈 상태 1회, transient local)
  service        cancel 서비스만(지연 뒤 응답. 지연이 음수면 응답하지 않음)
  status+service 위 둘을 **한 노드**에서
  status+service2 status와 cancel 서비스를 **같은 context의 다른 노드**에서(같은 participant, 다른 노드의 writer)
  action+extra   action 서버 + 같은 context의 다른 노드가 같은 이름의 cancel 서비스를 하나 더 제공
  goal           목표 하나를 보내 수락을 확인하고 끝낸다(상태가 생긴다)
  writers        두 context와 두 노드에서 발행자를 만들고 그대로 대기(식별자 비교용)
표준 출력: ready / CANCEL_RECEIVED / CANCEL_GOAL / GOAL_ACCEPTED
"""
import sys
import threading
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from example_interfaces.action import Fibonacci
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

ACTION = '/d5/nav2/navigate_to_pose'
STATUS = ACTION + '/_action/status'
CANCEL = ACTION + '/_action/cancel_goal'
TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def say(text):
    print(text, flush=True)


def action_server(node):
    group = ReentrantCallbackGroup()

    def execute(goal):
        while rclpy.ok() and not goal.is_cancel_requested:
            time.sleep(0.02)
        if goal.is_cancel_requested:
            goal.canceled()
        return Fibonacci.Result()

    def cancel(_goal):
        say('CANCEL_GOAL')
        return CancelResponse.ACCEPT
    return ActionServer(node, Fibonacci, ACTION, execute_callback=execute, cancel_callback=cancel, callback_group=group)


def status_publisher(node):
    pub = node.create_publisher(GoalStatusArray, STATUS, TL)
    pub.publish(GoalStatusArray())
    return pub


def cancel_service(node, delay):
    def reply(_request, response):
        say('CANCEL_RECEIVED')
        if delay < 0:
            time.sleep(3600)
        time.sleep(delay)
        response.return_code = CancelGoal.Response.ERROR_NONE
        return response
    return node.create_service(CancelGoal, CANCEL, reply, callback_group=ReentrantCallbackGroup())


def main():
    mode, tag = sys.argv[1], sys.argv[2]
    delay = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=4)
    # 보안 구성에서 필요한 권한을 최소로 두려고 파라미터 서비스와 rosout을 만들지 않는다.
    quiet = dict(start_parameter_services=False, enable_rosout=False)
    node = rclpy.create_node('fake_%s' % tag, **quiet)
    executor.add_node(node)
    keep = []
    if mode in ('action', 'action+extra'):
        keep.append(action_server(node))
    if mode in ('status', 'status+service', 'status+service2'):
        keep.append(status_publisher(node))
    if mode in ('service', 'status+service'):
        keep.append(cancel_service(node, delay))
    if mode in ('status+service2', 'action+extra'):
        second = rclpy.create_node('fake_%s_second' % tag, **quiet)
        executor.add_node(second)
        keep.append((second, cancel_service(second, delay)))
    if mode == 'goal':
        client = ActionClient(node, Fibonacci, ACTION)
        if not client.wait_for_server(timeout_sec=10):
            say('NO_SERVER')
            return 1
        future = client.send_goal_async(Fibonacci.Goal(order=3))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10, executor=executor)
        say('GOAL_ACCEPTED' if future.done() and future.result().accepted else 'GOAL_NOT_ACCEPTED')
        time.sleep(0.3)
        return 0
    if mode == 'writers':
        other = rclpy.context.Context()
        rclpy.init(context=other)
        elsewhere = rclpy.create_node('fake_%s_ctx2' % tag, context=other, **quiet)
        second = rclpy.create_node('fake_%s_second' % tag, **quiet)
        keep += [node.create_publisher(String, '/proto/writers', 1), second.create_publisher(String, '/proto/writers', 1),
                 elsewhere.create_publisher(String, '/proto/writers', 1)]
    say('ready')
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()                       # participant를 정리해 그래프에서 바로 사라지게 한다
    return 0


if __name__ == '__main__':
    sys.exit(main())
