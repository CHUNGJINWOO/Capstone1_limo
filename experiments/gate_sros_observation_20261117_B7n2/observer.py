import json,time
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import TransitionEvent
from action_msgs.msg import GoalStatusArray
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
rclpy.init();n=Node('gate_readonly_diagnostic');clients={};pending={};q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
def emit(**d):print(json.dumps(dict(mono=time.monotonic(),**d)),flush=True)
for name in ('bt_navigator','controller_server'):
 clients[name]=n.create_client(GetState,'/'+name+'/get_state');pending[name]=False
 n.create_subscription(TransitionEvent,'/'+name+'/transition_event',lambda m,name=name:emit(kind='event',node=name,state=m.goal_state.label),10)
for action in ('navigate_to_pose','follow_path'):
 n.create_subscription(GoalStatusArray,'/'+action+'/_action/status',lambda m,a=action:emit(kind='status',action=a,statuses=[dict(uuid=bytes(g.goal_info.goal_id.uuid).hex(),status=g.status) for g in m.status_list]),q)
def tick():
 for name,c in clients.items():
  emit(kind='ready',node=name,ready=c.service_is_ready(),pending=pending[name])
  if c.service_is_ready() and not pending[name]:
   pending[name]=True;f=c.call_async(GetState.Request())
   def done(f,name=name):
    pending[name]=False
    try:emit(kind='response',node=name,state=f.result().current_state.label)
    except Exception as e:emit(kind='error',node=name,error=type(e).__name__)
   f.add_done_callback(done)
n.create_timer(1.,tick)
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:n.destroy_node();rclpy.try_shutdown()
