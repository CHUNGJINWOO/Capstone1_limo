"""Real rclpy callbacks with synthetic images/odometry and stubbed TF."""
import json,time,types,unittest
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry
from ground_memory_node import Mapper

def tf(x=0,y=0,z=0,q=(0,0,0,1)):
 return types.SimpleNamespace(transform=types.SimpleNamespace(translation=types.SimpleNamespace(x=x,y=y,z=z),rotation=types.SimpleNamespace(x=q[0],y=q[1],z=q[2],w=q[3])))
class TestNode(unittest.TestCase):
 @classmethod
 def setUpClass(cls):rclpy.init()
 @classmethod
 def tearDownClass(cls):rclpy.shutdown()
 def setUp(self):
  self.n=Mapper();self.n.set_parameters([Parameter('floor_z_base_m',value=0.),Parameter('optical_frame',value='cam_optical'),Parameter('map_version_id',value='sim-map'),Parameter('calibration_id',value='test-camera')]);self.align=(0.,0.,0.)
  def lookup(parent,child,stamp):
   if (parent,child)==('odom','cam_optical'):return tf(.12,0,.5,(-.5,.5,-.5,.5))
   if (parent,child)==('odom','base_footprint'):return tf()
   if (parent,child)==('map','odom'):return tf(self.align[0],self.align[1])
   raise ValueError('missing TF')
  self.n.tf=types.SimpleNamespace(lookup_transform=lookup)
  i=CameraInfo();i.width=320;i.height=240;i.header.frame_id='cam_optical';i.k=[80.,0.,160.,0.,80.,120.,0.,0.,1.];self.n.on_info(i)
 def tearDown(self):self.n.destroy_node()
 def sample(self):
  v=np.arange(240,dtype=np.float32)[:,None];rows=np.broadcast_to(v,(240,320));depth=np.zeros((240,320),dtype=np.float32);np.divide(40.,rows-120.,out=depth,where=rows>120)
  stamp=self.n.get_clock().now().to_msg();o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_footprint';o.header.stamp=stamp
  for i in (0,7,35):o.pose.covariance[i]=.004
  self.n.on_odom(o);m=Image();m.header.frame_id='cam_optical';m.header.stamp=stamp;m.width=320;m.height=240;m.step=1280;m.encoding='32FC1';m.data=depth.tobytes();self.n.last_processed=0;return m
 def test_actual_messages_make_observation_only_map(self):
  self.n.on_image(self.sample());self.assertGreater(len(self.n.mem.cells),0);self.assertEqual(self.n.last_detail,'OBSERVATION_ONLY');self.assertEqual(self.n.mem.wheel_sweep((0,0,0))['state'],'UNKNOWN')
 def test_unknown_covariance_blocks(self):
  m=self.sample();self.n.odom.pose.covariance[0]=0.;self.n.on_image(m);self.assertEqual(self.n.last_detail,'pose_covariance_unavailable');self.assertFalse(self.n.mem.cells)
 def test_map_jump_latches(self):
  self.n.on_image(self.sample());self.align=(1.,0.,0.);self.n.on_image(self.sample());self.assertEqual(self.n.mem.invalid_reason,'map_alignment_jump')
 def test_wrong_frame_blocks(self):
  m=self.sample();m.header.frame_id='wrong';self.n.on_image(m);self.assertIn('depth_stale_or_missing_frame',self.n.last_detail)
 def test_missing_tf_blocks(self):
  m=self.sample();self.n.tf=types.SimpleNamespace(lookup_transform=lambda *a:(_ for _ in ()).throw(ValueError('TF unavailable')));self.n.on_image(m);self.assertIn('TF unavailable',self.n.last_detail)
if __name__=='__main__':unittest.main(verbosity=2)
