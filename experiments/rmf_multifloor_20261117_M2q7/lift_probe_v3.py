#!/usr/bin/env python3
"""SIM_ONLY probe of installed RMF Gazebo lift; never used with a real lift."""
import json,time,sys
import rclpy
from rclpy.node import Node
from rmf_lift_msgs.msg import LiftRequest,LiftState
from lift_backend import SimRmfLiftBackend
class Probe(Node):
 def __init__(self):
  super().__init__('sim_only_lift_probe'); self.backend=SimRmfLiftBackend(self,sim_only=True); self.sub=self.create_subscription(LiftState,'/lift_states',self.on_state,10); self.start=time.monotonic(); self.sent=False; self.events=[]; self.initial=None
 def on_state(self,m):
  if m.lift_name!='lift_1': return
  e={'t':round(time.monotonic()-self.start,3),'floor':m.current_floor,'destination':m.destination_floor,'door':int(m.door_state),'motion':int(m.motion_state),'session':m.session_id}
  if not self.events or e|{'t':0} != self.events[-1]|{'t':0}: self.events.append(e); print(json.dumps(e),flush=True)
  if self.initial is None: self.initial=e
 def send(self):
  self.backend.request('lift_1','sim_only_probe','L2')
rclpy.init();n=Probe(); deadline=time.monotonic()+75; next_send=0
try:
 while time.monotonic()<deadline:
  rclpy.spin_once(n,timeout_sec=.1)
  if n.initial and time.monotonic()>next_send and n.initial['floor']=='L1': n.send();next_send=time.monotonic()+.5;n.sent=True
  if n.sent and any(e['floor']=='L2' and e['motion']==LiftState.MOTION_STOPPED and e['door']==LiftState.DOOR_OPEN and e['session']=='sim_only_probe' for e in n.events): print('RESULT PASS L1_TO_L2',flush=True);sys.exit(0)
 print('RESULT FAIL_OR_TIMEOUT initial=%s sent=%s' % (n.initial,n.sent),flush=True);sys.exit(1)
finally: n.destroy_node();rclpy.shutdown()
