import os, socket, tempfile, threading, time, unittest
from pathlib import Path
if os.environ.get('CAPSTONE_PRIVATE_ROS_TEST')!='1' or {n for _,n in socket.if_nameindex()}!={'lo'}:
    raise RuntimeError('private network required')
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from arbiter import Arbiter

def wait(fn,t=6):
    end=time.monotonic()+t
    while time.monotonic()<end:
        if fn():return True
        time.sleep(.01)
    return False

class Tests(unittest.TestCase):
 def test_real_action(self):
    rclpy.init(); servernode=Node('phase16_mock_server'); clientnode=Node('phase16_agent_probe')
    group=ReentrantCallbackGroup(); release=threading.Event(); received=[]; cancel=[]
    def goal(req):
        if req.pose.pose.position.x==3:time.sleep(.6)
        return GoalResponse.ACCEPT
    def execute(h):
        received.append(bytes(h.goal_id.uuid).hex()); x=h.request.pose.pose.position.x
        if x==1:
            time.sleep(.15);h.succeed();return NavigateToPose.Result()
        while not h.is_cancel_requested:time.sleep(.01)
        cancel.append(bytes(h.goal_id.uuid).hex());release.wait(6)
        h.canceled();return NavigateToPose.Result()
    server=ActionServer(servernode,NavigateToPose,'/phase16_nav',execute,goal_callback=goal,
                        cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
    client=ActionClient(clientnode,NavigateToPose,'/phase16_nav')
    ex=MultiThreadedExecutor(num_threads=6)
    ex.add_node(servernode);ex.add_node(clientnode)
    thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
    try:
     self.assertTrue(client.wait_for_server(timeout_sec=5))
     with tempfile.TemporaryDirectory() as tmp:
      generation=('gate-a',1,1,1); a=Arbiter(client,Path(tmp)/'journal.json',generation)
      self.assertEqual(a.submit('WEB','w1',generation,1),'RESERVED')
      self.assertTrue(wait(lambda:a.active is None));self.assertEqual(a.submit('WEB','w1',generation,1),'DUPLICATE')
      print('PASS web_terminal_and_idempotency',flush=True)
      barrier=threading.Barrier(3); responses=[]
      def race(owner,cmd):barrier.wait();responses.append(a.submit(owner,cmd,generation,2))
      ts=[threading.Thread(target=race,args=('RMF','r1')),threading.Thread(target=race,args=('EXPLORE','e1'))]
      for t in ts:t.start()
      barrier.wait()
      for t in ts:t.join()
      self.assertCountEqual(responses,['RESERVED','BLOCKED'])
      self.assertTrue(wait(lambda:a.active and a.active['uuid']))
      owner=a.active['owner']; owned=a.active['uuid'];self.assertTrue(a.stop(owner))
      self.assertTrue(wait(lambda:owned in cancel));self.assertTrue(wait(lambda:a.active['state']=='CANCEL_ACK'))
      self.assertEqual(a.submit('WEB','w2',generation),'BLOCKED')
      self.assertFalse(a._result('incorrect',None)); self.assertEqual(a.active['uuid'],owned)
      print('PASS concurrent_one_reserved cancel_ack_not_terminal wrong_uuid_blocked',flush=True)
      release.set();self.assertTrue(wait(lambda:a.active is None));release.clear()
      self.assertEqual(a.submit('EXPLORE','e2',generation,3),'RESERVED')
      self.assertTrue(a.stop('EXPLORE'))
      self.assertTrue(wait(lambda:a.active and a.active['uuid'] in cancel))
      self.assertTrue(a.reconcile)
      self.assertEqual(a.submit('WEB','w3',generation),'BLOCKED')
      saved=Arbiter(client,Path(tmp)/'journal.json',generation)
      self.assertTrue(saved.reconcile);self.assertEqual(saved.submit('RMF','r2',generation),'BLOCKED')
      print('PASS late_accept_cancel terminal_missing_disk_reload_blocked',flush=True)
      release.set();self.assertTrue(wait(lambda:a.active is None))
      self.assertTrue(a.reconcile);a.invalidate(('gate-b',0,2,2))
      self.assertEqual(a.submit('WEB','w4',generation),'BLOCKED')
      self.assertEqual(a.submit('WEB','w5',('gate-b',0,2,2)),'BLOCKED')
      print('PASS gate_generation_change_and_no_automatic_rearm',flush=True)
    finally:
     release.set();ex.shutdown(timeout_sec=5);thread.join(timeout=5);client.destroy();server.destroy()
     servernode.destroy_node();clientnode.destroy_node();rclpy.shutdown()

if __name__=='__main__':unittest.main(verbosity=2)
