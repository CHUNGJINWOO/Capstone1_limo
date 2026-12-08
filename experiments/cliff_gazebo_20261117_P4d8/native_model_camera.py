#!/usr/bin/env python3
"""SIM_ONLY: project the configured Gazebo pinhole model into CameraInfo.
Does not publish velocity, Gate input, or any real-camera calibration.
"""
import copy,hashlib,math,os,socket,xml.etree.ElementTree as ET
if os.environ.get("CAPSTONE_PRIVATE_ROS_TEST") != "1" or {n for _,n in socket.if_nameindex()} != {"lo"} or not os.path.isfile("/dev/capstone_sim_masked"):
 raise SystemExit("SIM_ONLY camera adapter requires private network and masked devices")
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer,TransformListener,StaticTransformBroadcaster

class ModelCamera(Node):
 def __init__(self):
  super().__init__('sim_model_camera_adapter')
  self.declare_parameter('model_sdf','');p=self.get_parameter('model_sdf').value
  if not p or not os.path.isfile(p):raise ValueError('explicit model SDF required')
  root=ET.parse(p).getroot(); sensor=root.find(".//link[@name='base_footprint']/sensor[@name='depth_camera']")
  if sensor is None or sensor.attrib.get('type')!='depth_camera':raise ValueError('unexpected model camera')
  self.w=int(sensor.findtext('camera/image/width'));self.h=int(sensor.findtext('camera/image/height'));fov=float(sensor.findtext('camera/horizontal_fov'))
  self.pose=[float(x) for x in sensor.findtext('pose').split()];self.frame=sensor.findtext('ignition_frame_id')
  if len(self.pose)!=6 or any(abs(v)>1e-9 for v in self.pose[3:]) or not 0<fov<math.pi or not self.frame:raise ValueError('unsupported model pose/FOV/frame')
  self.fx=self.w/(2*math.tan(fov/2));self.fy=self.fx;self.cx=self.w/2;self.cy=self.h/2
  self.sha=hashlib.sha256(open(p,'rb').read()).hexdigest();self.get_logger().info(f'SIM_ONLY SDF sha256={self.sha}, image={self.w}x{self.h}, FOV={fov}, frame={self.frame}, pose={self.pose}')
  self.tf=Buffer();self.listener=TransformListener(self.tf,self);self.static=StaticTransformBroadcaster(self)
  t=TransformStamped();t.header.stamp=self.get_clock().now().to_msg();t.header.frame_id=self.frame;t.child_frame_id='sim_depth_optical';q=t.transform.rotation;q.x=-.5;q.y=.5;q.z=-.5;q.w=.5;self.static.sendTransform(t)
  self.pub=self.create_publisher(Image,'/sim/cliff/depth_image',qos_profile_sensor_data);self.info=self.create_publisher(CameraInfo,'/sim/cliff/camera_info',qos_profile_sensor_data)
  self.native_info=None;self.create_subscription(CameraInfo,'/camera/camera_info',self.on_info,qos_profile_sensor_data)
  self.create_subscription(Image,'/camera/depth_image',self.on_image,qos_profile_sensor_data);self.last_error=''
 def on_info(self,m):self.native_info=m
 def on_image(self,m):
  try:
   if m.header.frame_id!=self.frame or (m.width,m.height)!=(self.w,self.h) or m.encoding!='32FC1':raise ValueError('image does not match SDF')
   t=self.tf.lookup_transform('base_footprint',self.frame,Time.from_msg(m.header.stamp)).transform
   p=t.translation;q=t.rotation
   if max(abs(p.x-self.pose[0]),abs(p.y-self.pose[1]),abs(p.z-self.pose[2]))>.005 or abs(q.x)+abs(q.y)+abs(q.z)+abs(abs(q.w)-1)>.005:raise ValueError('TF extrinsics do not match SDF')
   native=self.native_info
   if native is None or native.header.frame_id != self.frame or (native.width,native.height)!=(self.w,self.h):raise ValueError('native CameraInfo missing or mismatched')
   image_stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9; info_stamp=native.header.stamp.sec+native.header.stamp.nanosec/1e9
   if not -.1 <= image_stamp-info_stamp <= .3:raise ValueError('native CameraInfo is stale')
   if any(not math.isfinite(x) for x in list(native.k)+list(native.d)) or abs(native.k[0]-self.fx)>1e-3 or abs(native.k[4]-self.fy)>1e-3 or abs(native.k[2]-self.cx)>1e-3 or abs(native.k[5]-self.cy)>1e-3:raise ValueError('native CameraInfo disagrees with SDF')
   info=copy.deepcopy(native);info.header.frame_id='sim_depth_optical'
   self.info.publish(info);img=copy.copy(m);img.header=copy.deepcopy(m.header);img.header.frame_id='sim_depth_optical';self.pub.publish(img)
  except Exception as e:
   err=str(e)
   if err!=self.last_error:self.get_logger().warning('SIM_ONLY image rejected: '+err);self.last_error=err

def main():
 rclpy.init();n=ModelCamera()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
