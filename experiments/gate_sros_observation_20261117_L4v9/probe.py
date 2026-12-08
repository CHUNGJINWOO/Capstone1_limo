"""Private-network-only ROS 2 security probes. No production control code."""
import os, socket, sys, threading, time
if os.environ.get('CAPSTONE_PRIVATE_ROS_TEST') != '1' or {n for _, n in socket.if_nameindex()} != {'lo'}:
    raise RuntimeError('Private network required')
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav2_msgs.action import FollowPath
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal

def wait(p, timeout=8):
    t = time.monotonic() + timeout
    while time.monotonic() < t:
        if p(): return True
        time.sleep(.02)
    return False

def main(role):
    enclave = {'server':'server', 'agent':'probe', 'goal':'unauthorized', 'cancel':'unauthorized',
               'bad_enclave':'missing', 'other':'other'}[role]
    rclpy.init(args=['--ros-args', '--enclave', '/' + enclave])
    name = {'server':'mock_server', 'agent':'agent_probe', 'goal':'unauthorized_probe',
            'cancel':'unauthorized_probe', 'bad_enclave':'unauthorized_probe', 'other':'other_probe'}[role]
    node = Node(name, enable_rosout=False, start_parameter_services=False)
    ex = MultiThreadedExecutor(num_threads=5); ex.add_node(node)
    thread = threading.Thread(target=ex.spin, daemon=True); thread.start()
    action = None
    try:
        if role == 'server':
            def execute(h):
                print('SERVER_GOAL '+bytes(h.goal_id.uuid).hex(), flush=True)
                for _ in range(400):
                    if h.is_cancel_requested:
                        h.canceled(); print('SERVER_TERMINAL_CANCELED', flush=True); return FollowPath.Result()
                    h.publish_feedback(FollowPath.Feedback()); time.sleep(.05)
                h.abort(); return FollowPath.Result()
            def cancel(h):
                print('SERVER_CANCEL '+bytes(h.goal_id.uuid).hex(), flush=True); return CancelResponse.ACCEPT
            action = ActionServer(node, FollowPath, '/follow_path', execute, cancel_callback=cancel, callback_group=ReentrantCallbackGroup())
            print('SERVER_READY', flush=True)
            time.sleep(25)
        elif role in ('agent', 'other', 'goal'):
            action = ActionClient(node, FollowPath, '/follow_path')
            if not action.wait_for_server(timeout_sec=4):
                print('GOAL_SERVER_UNAVAILABLE', flush=True); return 3
            received=[]; statuses=[]
            node.create_subscription(GoalStatusArray, '/follow_path/_action/status', lambda m: statuses.append(len(m.status_list)), 10)
            future = action.send_goal_async(FollowPath.Goal(), feedback_callback=lambda _: received.append(1))
            if not wait(future.done): print('GOAL_TIMEOUT', flush=True); return 4
            handle = future.result()
            if not handle.accepted: print('GOAL_REJECTED', flush=True); return 5
            print('GOAL_ACCEPTED '+bytes(handle.goal_id.uuid).hex(), flush=True)
            if role == 'goal': return 0
            result=handle.get_result_async()
            if role == 'agent':
                if not wait(result.done, timeout=12): print('RESULT_TIMEOUT',flush=True); return 7
                print('TERMINAL='+str(result.result().status)+' (empty test path)',flush=True)
                return 0 if result.result().status==GoalStatus.STATUS_ABORTED else 8
            if role == 'other':
                time.sleep(16)
                print('OTHER_DONE_BEFORE_OWN_CANCEL='+str(result.done()), flush=True)
            else:
                time.sleep(11)
            cancel=handle.cancel_goal_async()
            if not wait(cancel.done): print('CANCEL_TIMEOUT',flush=True); return 6
            ids=[bytes(g.goal_id.uuid).hex() for g in cancel.result().goals_canceling]
            print('OWN_CANCEL_MATCH='+str(ids==[bytes(handle.goal_id.uuid).hex()]),flush=True)
            if not wait(result.done): print('RESULT_TIMEOUT',flush=True); return 7
            print('TERMINAL='+str(result.result().status)+' FEEDBACK='+str(len(received))+' STATUS='+str(len(statuses)),flush=True)
            return 0 if result.result().status==GoalStatus.STATUS_CANCELED and ids==[bytes(handle.goal_id.uuid).hex()] else 8
        elif role == 'cancel':
            client=node.create_client(CancelGoal, '/follow_path/_action/cancel_goal')
            if not client.wait_for_service(timeout_sec=4): print('CANCEL_SERVER_UNAVAILABLE',flush=True); return 3
            future=client.call_async(CancelGoal.Request())
            if not wait(future.done): print('CANCEL_TIMEOUT',flush=True); return 4
            print('CANCEL_ALL_RESPONSE count='+str(len(future.result().goals_canceling)),flush=True); return 0
    finally:
        ex.shutdown(timeout_sec=3); thread.join(timeout=3)
        if action is not None: action.destroy()
        node.destroy_node(); rclpy.shutdown()
    return 0

if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
