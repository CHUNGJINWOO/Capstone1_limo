"""SIM_ONLY FollowPath relay; no authenticated clients or production safety claims."""
import json, os, threading, time, uuid
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient,ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from nav2_msgs.action import FollowPath
from unique_identifier_msgs.msg import UUID
from action_msgs.msg import GoalStatus

class Gateway(Node):
 def __init__(self,journal):
  super().__init__('followpath_gateway');self.journal=journal;self.lock=threading.RLock();self.records={};self.busy=False;self.child_handle=None
  try:
   with open(journal) as f:self.records=json.load(f)
   if not isinstance(self.records,dict):raise ValueError('bad journal')
   self.blocked=any(v.get('state') not in ('SUCCEEDED','CANCELED','ABORTED','REJECTED') for v in self.records.values())
  except FileNotFoundError:self.blocked=False
  except Exception:self.blocked=True
  self.cg=ReentrantCallbackGroup();self.client=ActionClient(self,FollowPath,'/controller_follow_path',callback_group=self.cg)
  self.server=ActionServer(self,FollowPath,'/gateway_follow_path',execute_callback=self.execute,goal_callback=self.goal,cancel_callback=self.cancel,callback_group=self.cg)
 def save(self):
  tmp=self.journal+'.tmp'
  with open(tmp,'w') as f:json.dump(self.records,f);f.flush();os.fsync(f.fileno())
  os.replace(tmp,self.journal);fd=os.open(os.path.dirname(self.journal),os.O_DIRECTORY)
  try:os.fsync(fd)
  finally:os.close(fd)
 def goal(self,request):
  with self.lock:
   if self.blocked or self.busy:return GoalResponse.REJECT
   self.busy=True;return GoalResponse.ACCEPT
 def cancel(self,handle):
  with self.lock:
   if self.child_handle is not None:self.child_handle.cancel_goal_async()
  return CancelResponse.ACCEPT
 def execute(self,up):
  parent=bytes(up.goal_id.uuid).hex(); child=uuid.uuid4();rec=dict(parent=parent,child=child.hex,state='MAY_HAVE_SENT')
  with self.lock:
   self.records[parent]=rec
   try:self.save()
   except Exception:self.blocked=True;up.abort();return FollowPath.Result()
  if not self.client.wait_for_server(timeout_sec=3):
   with self.lock:self.blocked=True
   up.abort();return FollowPath.Result()
  sent=threading.Event();box={}
  def accepted(f):
   try:box['handle']=f.result()
   except Exception:box['handle']=None
   sent.set()
  def feedback(f):up.publish_feedback(f.feedback)
  self.client.send_goal_async(up.request,feedback_callback=feedback,goal_uuid=UUID(uuid=list(child.bytes))).add_done_callback(accepted)
  if not sent.wait(4) or box.get('handle') is None:
   with self.lock:self.blocked=True
   up.abort();return FollowPath.Result()
  h=box['handle']
  if bytes(h.goal_id.uuid).hex()!=child.hex:
   with self.lock:self.blocked=True
   up.abort();return FollowPath.Result()
  if not h.accepted:
   with self.lock:rec['state']='REJECTED';self.save();self.busy=False
   up.abort();return FollowPath.Result()
  with self.lock:
   self.child_handle=h;rec['state']='ACCEPTED';self.save()
   if up.is_cancel_requested:h.cancel_goal_async()
  done=threading.Event();result={}
  def complete(f):
   try:result['value']=f.result()
   except Exception:pass
   done.set()
  h.get_result_async().add_done_callback(complete)
  if not done.wait(15) or 'value' not in result:
   with self.lock:self.blocked=True
   up.abort();return FollowPath.Result()
  x=result['value'];states={GoalStatus.STATUS_SUCCEEDED:'SUCCEEDED',GoalStatus.STATUS_CANCELED:'CANCELED',GoalStatus.STATUS_ABORTED:'ABORTED'}
  if x.status not in states:
   with self.lock:self.blocked=True
   up.abort();return FollowPath.Result()
  with self.lock:
   rec['state']=states[x.status];self.save();self.busy=False;self.child_handle=None
  if x.status==GoalStatus.STATUS_SUCCEEDED:up.succeed()
  elif x.status==GoalStatus.STATUS_CANCELED:up.canceled()
  else:up.abort()
  return x.result
