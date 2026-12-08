#!/usr/bin/env python3
"""[Claude-04 D28] explore_lite 모의: 기동 즉시 목표를 보낸다. resume=false에서는 새 목표를 멈추기만 하고 **취소하지 않는다**
(Agent의 전체 취소가 실제로 필요한 최악의 경우)."""
import json, os, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool
from nav2_msgs.action import NavigateToPose


def event(kind, **kw):
    with open(os.environ['E2E_EVENTS'], 'a') as f:
        f.write(json.dumps(dict(t=time.monotonic(), kind=kind, **kw)) + '\n')


def main():
    rclpy.init()
    n = Node('explore_node')
    st = {'on': True, 'busy': False}
    cli = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    n.create_subscription(Bool, '/explore/resume', lambda m: (st.update(on=bool(m.data)), event('resume', value=bool(m.data))), 10)

    def done(_):
        st['busy'] = False

    def accepted(f):
        h = f.result()
        if not h.accepted:
            st['busy'] = False; return
        h.get_result_async().add_done_callback(done)

    def tick():
        if st['on'] and not st['busy'] and cli.server_is_ready():
            st['busy'] = True; event('explore_send')
            g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x = 0.5; g.pose.pose.orientation.w = 1.0
            cli.send_goal_async(g).add_done_callback(accepted)
    n.create_timer(0.3, tick)
    rclpy.spin(n)


if __name__ == '__main__':
    main()
