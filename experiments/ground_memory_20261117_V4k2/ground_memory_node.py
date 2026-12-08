#!/usr/bin/env python3
"""Read-only ground observation mapper: no actuator, no Nav2/Gate input."""
import json, math, os, time, uuid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry,OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener
from limo_depth_obstacles.filtering import rotation
from ground_memory import GroundMemory
from cliff_core import depth_to_points

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def seconds(stamp):return stamp.sec+stamp.nanosec*1e-9

class Mapper(Node):
 def __init__(self):
  super().__init__('ground_memory_mapper')
  defaults={'depth_topic':'/sim/cliff/depth_image','camera_info_topic':'/sim/cliff/camera_info','odom_topic':'/odom_nav2','optical_frame':'','base_frame':'base_footprint','tracking_frame':'odom','map_frame':'map','floor_z_base_m':-999.0,'max_input_age_s':.5,'max_odom_skew_s':.3,'resolution_m':.05,'save_path':'','map_version_id':'','calibration_id':'','session_id':'','load_path':''}
  for k,v in defaults.items():self.declare_parameter(k,v)
  self.mem=GroundMemory(resolution=self.p('resolution_m'));self.info=None;self.odom=None;self.last_input=None;self.last_detail='NO_DATA';self.last_processed=0.;self.last_pose=None;self.pending_image=None
  self.tf=Buffer();self.listener=TransformListener(self.tf,self);self.pub=self.create_publisher(OccupancyGrid,'/ground_memory/observed_grid',1);self.status=self.create_publisher(String,'/ground_memory/status',10)
  self.create_subscription(CameraInfo,self.p('camera_info_topic'),self.on_info,qos_profile_sensor_data);self.create_subscription(Image,self.p('depth_topic'),self.on_image,qos_profile_sensor_data);self.create_subscription(Odometry,self.p('odom_topic'),self.on_odom,qos_profile_sensor_data)
  self.create_service(Trigger,'/ground_memory/save',self.save)
  self.steady=Clock(clock_type=ClockType.STEADY_TIME);self.create_timer(.5,self.publish,clock=self.steady);self.create_timer(.05,self.retry_pending,clock=self.steady)
  self.session=self.p('session_id') or uuid.uuid4().hex
  if self.p('load_path'):
   expected={'map_version_id':self.p('map_version_id'),'calibration_id':self.p('calibration_id'),'session_id':self.session,'tracking_frame':self.p('tracking_frame')}
   if not all(expected.values()): raise ValueError('explicit snapshot identity required')
   self.mem=GroundMemory.load(self.p('load_path'),expected);self.mem.invalidate('reloaded_needs_alignment_review')
 def p(self,k):return self.get_parameter(k).value
 def on_info(self,m):self.info=m
 def on_odom(self,m):self.odom=m
 def on_image(self,m):
  if self.pending_image is None:self.pending_image=(m,time.monotonic())
  self.process_image(self.pending_image[0])
 def retry_pending(self):
  if self.pending_image is None:return
  m,received=self.pending_image
  if time.monotonic()-received>self.p('max_input_age_s'):
   self.pending_image=None;self.last_input=None;self.last_detail='image_or_tf_timeout';return
  self.process_image(m)
 def process_image(self,m):
  now_m=time.monotonic()
  if now_m-self.last_processed<.25:return
  self.last_processed=now_m
  try:
   ts=seconds(m.header.stamp);now=self.get_clock().now().nanoseconds/1e9;age=now-ts
   if not self.p('optical_frame') or m.header.frame_id!=self.p('optical_frame') or not -.2<=age<=self.p('max_input_age_s'):raise ValueError('depth_stale_or_missing_frame')
   if not self.p('calibration_id') or not self.p('map_version_id'):raise ValueError('map_or_calibration_identity_missing')
   info=self.info;odom=self.odom
   if info is None or info.header.frame_id!=m.header.frame_id or info.width!=m.width or info.height!=m.height:raise ValueError('camera_info_unavailable')
   if odom is None or odom.header.frame_id!=self.p('tracking_frame') or odom.child_frame_id!=self.p('base_frame') or abs(ts-seconds(odom.header.stamp))>self.p('max_odom_skew_s'):raise ValueError('odometry_missing_or_stale')
   cov=odom.pose.covariance;vals=[float(cov[i]) for i in (0,7,35)]
   if any(not math.isfinite(v) or v<=0 for v in vals):raise ValueError('pose_covariance_unavailable')
   sigma=math.sqrt(max(vals[:2]));ysigma=math.sqrt(vals[2]);stamp=Time.from_msg(m.header.stamp)
   cam=self.tf.lookup_transform(self.p('tracking_frame'),m.header.frame_id,stamp).transform;base=self.tf.lookup_transform(self.p('tracking_frame'),self.p('base_frame'),stamp).transform;align=self.tf.lookup_transform(self.p('map_frame'),self.p('tracking_frame'),stamp).transform
   p=depth_to_points(m.data,m.width,m.height,m.step,m.encoding,bool(m.is_bigendian),info.k[0],info.k[4],info.k[2],info.k[5],stride=4)
   if len(p)==0:raise ValueError('depth_no_valid_points')
   offset=self.p('floor_z_base_m')
   if not math.isfinite(offset) or not -.5<=offset<=.1:raise ValueError('floor_calibration_unconfirmed')
   t=cam.translation;world=p@rotation(cam.rotation).T+np.array([t.x,t.y,t.z]);b=base.translation;pose=(b.x,b.y,yaw(base.rotation));ma=(align.translation.x,align.translation.y,yaw(align.rotation))
   count=self.mem.update(ts,pose,sigma,ysigma,world,b.z+offset,ma);self.last_pose=pose
   if self.mem.invalid_reason:raise ValueError(self.mem.invalid_reason)
   self.last_input=time.monotonic();self.last_detail='OBSERVATION_ONLY';self.pending_image=None;self.get_logger().debug(f'updated {count} cells')
  except Exception as e:self.last_input=None;self.last_detail=str(e)[:100]
 def publish(self):
  fresh=self.last_input is not None and time.monotonic()-self.last_input<=self.p('max_input_age_s');sweep=self.mem.wheel_sweep(self.last_pose) if self.last_pose else {'state':'UNKNOWN','reason':'pose_unavailable'}
  if not fresh and sweep.get('state') != 'RISK_OVERLAP':sweep={'state':'UNKNOWN','reason':'input_stale_or_invalid','remembered_result':sweep.get('state')}
  elif not fresh:sweep['input_stale']=True
  out={'contract':'ground-memory/0.1-observation-only','state':'INVALID' if self.mem.invalid_reason else ('FRESH_OBSERVATION' if fresh else 'UNKNOWN'),'reason':self.mem.invalid_reason or (self.last_detail if fresh or self.last_input is None else 'input_stale'),'drive_permission':False,'gate_connected':False,'tracking_frame':self.p('tracking_frame'),'map_version_id':self.p('map_version_id'),'session_id':self.session,'cell_count':len(self.mem.cells),'risk_count':sum(v['risk'] for v in self.mem.cells.values()),'wheel_sweep':sweep,'current_unobserved_never_safe':True,'last_observation_age_s':None if self.last_input is None else round(time.monotonic()-self.last_input,3)}
  msg=String();msg.data=json.dumps(out,allow_nan=False);self.status.publish(msg)
  if self.last_pose:
   g=OccupancyGrid();g.header.frame_id=self.p('tracking_frame');g.header.stamp=self.get_clock().now().to_msg();g.info.resolution=self.mem.res;g.info.width=g.info.height=120;ix=math.floor(self.last_pose[0]/self.mem.res)-60;iy=math.floor(self.last_pose[1]/self.mem.res)-60;g.info.origin.position.x=ix*self.mem.res;g.info.origin.position.y=iy*self.mem.res;g.info.origin.orientation.w=1.;data=np.full((120,120),-1,dtype=np.int8)
   for (x,y),v in self.mem.cells.items():
    if 0<=x-ix<120 and 0<=y-iy<120:data[y-iy,x-ix]=100 if v['risk'] else 50  # observed, never encoded as free space
   g.data=data.ravel().tolist();self.pub.publish(g)
 def save(self,req,res):
  path=self.p('save_path');meta={'map_version_id':self.p('map_version_id'),'calibration_id':self.p('calibration_id'),'session_id':self.session,'tracking_frame':self.p('tracking_frame')}
  if not path or not meta['map_version_id'] or not meta['calibration_id'] or os.path.exists(path):res.success=False;res.message='explicit new path, map version and calibration ID required; no overwrite';return res
  try:self.mem.save(path,meta);res.success=True;res.message='saved observation-only snapshot; revalidation required on reload'
  except Exception as e:res.success=False;res.message=str(e)[:120]
  return res

def main():
 rclpy.init();n=Mapper()
 try:rclpy.spin(n)
 finally:
  n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
