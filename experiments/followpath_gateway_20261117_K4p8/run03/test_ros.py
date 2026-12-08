import json,os,signal,socket,subprocess,sys,tempfile,threading,time,uuid
if os.environ.get('CAPSTONE_PRIVATE_ROS_TEST')!='1' or {n for _,n in socket.if_nameindex()}!={'lo'}:raise SystemExit('private network required')
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient,ActionServer,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import FollowPath
from unique_identifier_msgs.msg import UUID
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from gateway import Gateway

def spin(node):
 ex=MultiThreadedExecutor(num_threads=6);ex.add_node(node);threading.Thread(target=ex.spin,daemon=True).start();return ex

def wait(f,timeout=10):
 end=time.monotonic()+timeout
 while not f.done() and time.monotonic()<end:time.sleep(.02)
 if not f.done():raise TimeoutError('future')
 return f.result()

def process(role,journal):
 rclpy.init()
 if role=='gateway':
  n=Gateway(journal);print('GATEWAY_READY blocked='+str(n.blocked),flush=True)
 else:
  n=Node('mock_controller');cg=ReentrantCallbackGroup()
  def execute(h):
   print('CONTROLLER_GOAL '+bytes(h.goal_id.uuid).hex(),flush=True)
   for _ in range(180):
    if h.is_cancel_requested:h.canceled();print('CONTROLLER_CANCELED '+bytes(h.goal_id.uuid).hex(),flush=True);return FollowPath.Result()
    h.publish_feedback(FollowPath.Feedback());time.sleep(.05)
   h.succeed();return FollowPath.Result()
  n.srv=ActionServer(n,FollowPath,'/controller_follow_path',execute,cancel_callback=lambda h:CancelResponse.ACCEPT,callback_group=cg)
  print('CONTROLLER_READY',flush=True)
 ex=spin(n)
 try:
  while rclpy.ok():time.sleep(.1)
 finally:ex.shutdown();n.destroy_node();rclpy.try_shutdown()

def main():
 journal=os.environ['GW_JOURNAL'];out=os.environ['GW_OUTPUT'];procs=[];files=[]
 def spawn(role):
  f=open(os.path.join(out,role+str(len(procs))+'.log'),'w');files.append(f)
  p=subprocess.Popen([sys.executable,__file__,role,journal],stdout=f,stderr=subprocess.STDOUT,start_new_session=True);procs.append(p);return p
 def stop(p):
  if p.poll() is None:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=5)
 def check(name,ok,**data):
  print(json.dumps(dict(test=name,verdict='PASS' if ok else 'FAIL',**data)),flush=True)
  if not ok:raise AssertionError(name)
 try:
  controller=spawn('controller');gateway=spawn('gateway');rclpy.init();n=Node('gateway_test_client');ex=spin(n);cg=ReentrantCallbackGroup()
  ac=ActionClient(n,FollowPath,'/gateway_follow_path',callback_group=cg);direct=ActionClient(n,FollowPath,'/controller_follow_path',callback_group=cg)
  check('gateway_ready',ac.wait_for_server(timeout_sec=10));check('controller_ready',direct.wait_for_server(timeout_sec=10))
  original=uuid.uuid4();fb=[];h=wait(ac.send_goal_async(FollowPath.Goal(),goal_uuid=UUID(uuid=list(original.bytes)),feedback_callback=lambda x:fb.append(1)))
  check('parent_accepted',h.accepted,parent=original.hex)
  end=time.monotonic()+8;rec=None
  while time.monotonic()<end:
   try:
    rec=json.load(open(journal)).get(original.hex)
    if rec and rec['state']=='ACCEPTED' and fb:break
   except (OSError,ValueError):pass
   time.sleep(.05)
  check('uuid_mapping_and_feedback',bool(rec and rec['state']=='ACCEPTED' and rec['child']!=rec['parent'] and fb),record=rec,feedback=len(fb))
  other=wait(ac.send_goal_async(FollowPath.Goal()));check('concurrent_goal_rejected',not other.accepted)
  cancel=wait(h.cancel_goal_async());res=wait(h.get_result_async());check('cancel_and_terminal',len(cancel.goals_canceling)==1 and res.status==GoalStatus.STATUS_CANCELED,status=res.status)
  check('journal_terminal',json.load(open(journal))[original.hex]['state']=='CANCELED')
  untrusted=Node('untrusted_external');ex.add_node(untrusted);uc=ActionClient(untrusted,FollowPath,'/gateway_follow_path')
  check('untrusted_sees_gateway',uc.wait_for_server(timeout_sec=3))
  uh=wait(uc.send_goal_async(FollowPath.Goal()));check('untrusted_bypass_reproduced',uh.accepted,security='FAIL: untrusted accepted')
  wait(uh.cancel_goal_async());wait(uh.get_result_async());ex.remove_node(untrusted);untrusted.destroy_node()
  ha=wait(ac.send_goal_async(FollowPath.Goal()));check('cancel_all_target_accepted',ha.accepted)
  raw=n.create_client(CancelGoal,'/gateway_follow_path/_action/cancel_goal',callback_group=cg)
  check('cancel_all_available',raw.wait_for_service(timeout_sec=3))
  reply=wait(raw.call_async(CancelGoal.Request()));ra=wait(ha.get_result_async())
  check('cancel_all_reaches_gateway',len(reply.goals_canceling)==1 and ra.status==GoalStatus.STATUS_CANCELED,security='FAIL: no caller authorization')
  dh=wait(direct.send_goal_async(FollowPath.Goal()));check('direct_bypass_reproduced',dh.accepted,security='FAIL: no enforcement');wait(dh.cancel_goal_async());wait(dh.get_result_async())
  h2=wait(ac.send_goal_async(FollowPath.Goal()));check('restart_goal_accepted',h2.accepted)
  end=time.monotonic()+5
  while time.monotonic()<end:
   d=json.load(open(journal))
   if any(v['state']=='ACCEPTED' for v in d.values()):break
   time.sleep(.05)
  stop(gateway);gateway2=spawn('gateway');time.sleep(2)
  check('restart_journal_uncertain',any(v['state']=='ACCEPTED' for v in json.load(open(journal)).values()))
  ac2=ActionClient(n,FollowPath,'/gateway_follow_path',callback_group=cg);check('restart_gateway_discovered',ac2.wait_for_server(timeout_sec=6));h3=wait(ac2.send_goal_async(FollowPath.Goal()));check('restart_goal_rejected',not h3.accepted)
  print(json.dumps({'test':'security_gateway','verdict':'FAIL','reason':'direct controller bypass; auth and fencing absent'}),flush=True)
  ex.shutdown();n.destroy_node();rclpy.try_shutdown()
 finally:
  for p in procs:stop(p)
  for f in files:f.close()
if __name__=='__main__':
 if len(sys.argv)>1:process(sys.argv[1],sys.argv[2])
 else:main()
