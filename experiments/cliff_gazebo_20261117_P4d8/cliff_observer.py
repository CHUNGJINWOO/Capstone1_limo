#!/usr/bin/env python3
"""Read-only SIM_ONLY depth/CameraInfo/TF observer; does not stop motion."""
import json, math, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from cliff_core import depth_to_points, observe
from limo_depth_obstacles.filtering import rotation

class Observer(Node):
 def __init__(self):
  super().__init__('cliff_observer_sim_only')
  self.declare_parameter('depth_topic','/camera/depth_image')
  self.declare_parameter('camera_info_topic','/camera/depth/camera_info')
  self.declare_parameter('target_frame','base_footprint')
  self.declare_parameter('optical_frame','')  # Must be explicitly verified; camera_link is not necessarily optical.
  self.declare_parameter('max_age_s',0.5)
  self.tf=Buffer();self.listener=TransformListener(self.tf,self);self.info=None;self.last=None;self.last_stamp=None
  self.pub=self.create_publisher(String,'/cliff_detection/sim_observation',10)
  self.create_subscription(Image,self.get_parameter('depth_topic').value,self.on_depth,qos_profile_sensor_data)
  self.create_subscription(CameraInfo,self.get_parameter('camera_info_topic').value,self.on_info,qos_profile_sensor_data)
  self.watchdog_clock=Clock(clock_type=ClockType.STEADY_TIME)
  self.create_timer(.2,self.on_timer,clock=self.watchdog_clock)
 def emit(self,state,reason,**fields):
  payload=dict(contract='cliff-observation/0-sim',state=state,reason=reason,ttl_s=float(self.get_parameter('max_age_s').value),gate_connected=False,sim_only=True,confidence=None,confidence_reason='uncalibrated_prototype',coverage='forward_only_reverse_and_rotation_unobserved',**fields)
  m=String();m.data=json.dumps(payload,allow_nan=False);self.pub.publish(m)
 def on_info(self,m): self.info=m
 def on_depth(self,m):
  try:
   now=self.get_clock().now().nanoseconds/1e9; stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9; age=now-stamp
   if not m.header.frame_id or not math.isfinite(age) or not (-.2<=age<=float(self.get_parameter('max_age_s').value)): raise ValueError('stale_or_invalid_depth_stamp')
   if self.last_stamp is not None and stamp<=self.last_stamp: raise ValueError('nonadvancing_depth_stamp')
   i=self.info
   optical=self.get_parameter('optical_frame').value
   if not optical or m.header.frame_id != optical: raise ValueError('optical_frame_unverified_or_mismatch')
   if i is None or i.width!=m.width or i.height!=m.height or i.header.frame_id!=m.header.frame_id: raise ValueError('camera_info_missing_or_mismatched')
   k=i.k
   p=depth_to_points(m.data,m.width,m.height,m.step,m.encoding,bool(m.is_bigendian),k[0],k[4],k[2],k[5])
   tr=self.tf.lookup_transform(self.get_parameter('target_frame').value,m.header.frame_id,rclpy.time.Time.from_msg(m.header.stamp)).transform
   t=np.array([tr.translation.x,tr.translation.y,tr.translation.z]);
   if not np.isfinite(t).all(): raise ValueError('invalid_tf_translation')
   body=p@rotation(tr.rotation).T+t; result=observe(body)
   self.last=time.monotonic();self.last_stamp=stamp
   self.emit(result.pop('state'),result.pop('reason'),source_stamp=stamp,frame_id=m.header.frame_id,**result)
  except Exception as e:
   self.last=None;self.emit('UNKNOWN','depth_camera_info_or_tf_error',detail=str(e)[:160])
 def on_timer(self):
  if self.last is None or time.monotonic()-self.last>float(self.get_parameter('max_age_s').value):self.emit('UNKNOWN','depth_or_tf_not_fresh')

def main():
 rclpy.init();n=Observer()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
