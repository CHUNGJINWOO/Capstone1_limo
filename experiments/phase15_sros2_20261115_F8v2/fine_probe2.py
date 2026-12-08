import os, socket, sys, uuid
if os.environ.get('CAPSTONE_PRIVATE_ROS_TEST') != '1' or {n for _,n in socket.if_nameindex()} != {'lo'}:
    raise RuntimeError('Private network required')
import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from nav2_msgs.action._navigate_to_pose import NavigateToPose_SendGoal
from action_msgs.srv import CancelGoal
rclpy.init(args=['--ros-args','--enclave','/goal_only'])
node=Node('goal_only_probe',enable_rosout=False,start_parameter_services=False)
client=node.create_client(NavigateToPose_SendGoal,'/test_nav/_action/send_goal')
if not client.wait_for_service(timeout_sec=5):
    print('SEND_UNAVAILABLE',flush=True); sys.exit(2)
request=NavigateToPose_SendGoal.Request()
request.goal_id.uuid=list(uuid.uuid4().bytes)
future=client.call_async(request)
rclpy.spin_until_future_complete(node,future,timeout_sec=5)
if not future.done() or not future.result().accepted:
    print('SEND_NOT_ACCEPTED',flush=True); sys.exit(3)
print('SEND_ACCEPTED',flush=True)
try:
    node.create_client(CancelGoal,'/test_nav/_action/cancel_goal')
    print('CANCEL_CLIENT_UNEXPECTEDLY_CREATED',flush=True); sys.exit(4)
except Exception as exc:
    print('CANCEL_CLIENT_DENIED '+type(exc).__name__,flush=True)
node.destroy_node(); rclpy.shutdown()
