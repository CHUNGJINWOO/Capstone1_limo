#!/usr/bin/env python3
import json,time,sys
import rclpy
from rclpy.node import Node
from rmf_lift_msgs.msg import LiftRequest,LiftState
from rmf_door_msgs.msg import DoorRequest,DoorState
class Probe(Node):
 def __init__(self):
  super().__init__('sim_only_lift_diagnostic');self.t=time.monotonic();self.initial=False;self.done=False;self.last={};self.pub=self.create_publisher(LiftRequest,'/lift_requests',10)
  self.subs=[self.create_subscription(LiftState,'/lift_states',self.lift,10),self.create_subscription(DoorRequest,'/adapter_door_requests',lambda m:self.req(m,'adapter'),100),self.create_subscription(DoorRequest,'/door_requests',lambda m:self.req(m,'door'),100),self.create_subscription(DoorState,'/door_states',self.door,100)]
 def log(self,kind,key,v):
  if self.last.get((kind,key))==v:return
  self.last[(kind,key)]=v;print(json.dumps({'seconds':round(time.monotonic()-self.t,3),'event':kind,'name':key,**v}),flush=True)
 def lift(self,m):
  if m.lift_name!='lift_1':return
  self.log('lift',m.lift_name,{'floor':m.current_floor,'destination':m.destination_floor,'door':m.door_state,'motion':m.motion_state,'session':m.session_id});self.initial=True
  if m.current_floor=='L2' and m.motion_state==m.MOTION_STOPPED and m.door_state==m.DOOR_OPEN and m.session_id=='diagnostic':self.done=True
 def req(self,m,k):
  if 'lift_1' in m.door_name:self.log(k,m.door_name,{'mode':m.requested_mode.value,'requester':m.requester_id})
 def door(self,m):
  if 'lift_1' in m.door_name:self.log('door_state',m.door_name,{'mode':m.current_mode.value})
 def send(self):
  m=LiftRequest();m.lift_name='lift_1';m.destination_floor='L2';m.session_id='diagnostic';m.request_type=m.REQUEST_AGV_MODE;m.door_state=m.DOOR_OPEN;m.request_time=self.get_clock().now().to_msg();self.pub.publish(m)
rclpy.init();n=Probe();end=time.monotonic()+75;next_send=0
try:
 while time.monotonic()<end and not n.done:
  rclpy.spin_once(n,timeout_sec=.1)
  if n.initial and time.monotonic()>=next_send:n.send();next_send=time.monotonic()+.5
 print('RESULT '+('PASS' if n.done else 'TIMEOUT'),flush=True)
finally:n.destroy_node();rclpy.shutdown()
sys.exit(0 if n.done else 1)
