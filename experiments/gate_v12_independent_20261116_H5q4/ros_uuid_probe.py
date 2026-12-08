"""Isolated rclpy ActionServer UUID/low-level service probe; no Nav2 or motors."""
import os,socket,threading,time,unittest
if os.environ.get('CAPSTONE_PRIVATE_ROS_TEST')!='1' or {n for _,n in socket.if_nameindex()}!={'lo'}:raise SystemExit('private network required')
import rclpy
from rclpy.action import ActionClient,ActionServer,CancelResponse,GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from action_msgs.srv import CancelGoal
from action_msgs.msg import GoalStatus
from unique_identifier_msgs.msg import UUID

def wait(pred,timeout=6):
 end=time.monotonic()+timeout
 while time.monotonic()<end:
  if pred():return
  time.sleep(.01)
 raise AssertionError('timeout')
class Probe(unittest.TestCase):
 def test_goal_uuid_and_fresh_client_service_cancel_result(self):
  rclpy.init();server=Node('local_probe_server');a=Node('local_probe_client_a');b=None;ex=MultiThreadedExecutor(num_threads=4);stop=threading.Event();seen=[]
  group=ReentrantCallbackGroup()
  def execute(h):
   seen.append(bytes(h.goal_id.uuid).hex())
   while not h.is_cancel_requested and not stop.is_set():time.sleep(.01)
   if h.is_cancel_requested:h.canceled()
   else:h.abort()
   return NavigateToPose.Result()
  action=ActionServer(server,NavigateToPose,'probe_nav',goal_callback=lambda _:GoalResponse.ACCEPT,cancel_callback=lambda _:CancelResponse.ACCEPT,execute_callback=execute,callback_group=group)
  client=ActionClient(a,NavigateToPose,'probe_nav');ex.add_node(server);ex.add_node(a);thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
  try:
   self.assertTrue(client.wait_for_server(timeout_sec=5));uid=UUID(uuid=list(bytes.fromhex('0123456789abcdef0123456789abcdef')))
   future=client.send_goal_async(NavigateToPose.Goal(),goal_uuid=uid);wait(future.done);handle=future.result();self.assertTrue(handle.accepted);wait(lambda:bool(seen));self.assertEqual(seen,[bytes(uid.uuid).hex()])
   ex.remove_node(a);client.destroy();a.destroy_node();b=Node('local_probe_client_b');ex.add_node(b)
   cancel=b.create_client(CancelGoal,'/probe_nav/_action/cancel_goal');result=b.create_client(NavigateToPose.Impl.GetResultService,'/probe_nav/_action/get_result')
   self.assertTrue(cancel.wait_for_service(timeout_sec=3));self.assertTrue(result.wait_for_service(timeout_sec=3))
   req=CancelGoal.Request();req.goal_info.goal_id=uid;cf=cancel.call_async(req);wait(cf.done);resp=cf.result();self.assertEqual(resp.return_code,0);self.assertTrue(any(bytes(g.goal_id.uuid)==bytes(uid.uuid) for g in resp.goals_canceling))
   r=NavigateToPose.Impl.GetResultService.Request();r.goal_id=uid;rf=result.call_async(r);wait(rf.done);self.assertEqual(rf.result().status,GoalStatus.STATUS_CANCELED)
   print('RESULT explicit_uuid=matched fresh_client_low_level_cancel=accepted fresh_client_get_result=CANCELED',flush=True)
  finally:
   stop.set();ex.shutdown(timeout_sec=3);action.destroy();server.destroy_node()
   if b:b.destroy_node()
   rclpy.shutdown();thread.join(timeout=3)
if __name__=='__main__':unittest.main(verbosity=2)
