"""Real rclpy message/TF callback test with synthetic images, no motors."""
import time, unittest
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, CameraInfo
from cliff_observer import Observer

class TestObserver(unittest.TestCase):
 @classmethod
 def setUpClass(cls):rclpy.init()
 @classmethod
 def tearDownClass(cls):rclpy.shutdown()
 def setUp(self):
  self.n=Observer();self.events=[];self.n.emit=lambda state,reason,**kw:self.events.append((state,reason,kw))
  self.n.set_parameters([Parameter('optical_frame',value='cam_optical')])
  t=TransformStamped();t.header.frame_id='base_footprint';t.child_frame_id='cam_optical';t.header.stamp=self.n.get_clock().now().to_msg();t.transform.translation.z=.5
  t.transform.rotation.x=-.5;t.transform.rotation.y=.5;t.transform.rotation.z=-.5;t.transform.rotation.w=.5
  self.n.tf.set_transform_static(t,'test_only')
  i=CameraInfo();i.width=320;i.height=240;i.header.frame_id='cam_optical';i.k=[80.,0.,160.,0.,80.,120.,0.,0.,1.];self.n.on_info(i)
 def tearDown(self):self.n.destroy_node()
 def image(self,drop=False):
  v=np.arange(240,dtype=np.float32)[:,None]; rows=np.broadcast_to(v,(240,320));d=np.zeros((240,320),dtype=np.float32)
  np.divide(40.0,rows-120.0,out=d,where=rows>120)
  if drop:
   region=(d>.65)&(d<.76);d[region]*=1.3
  m=Image();m.header.frame_id='cam_optical';m.header.stamp=self.n.get_clock().now().to_msg();m.width=320;m.height=240;m.step=1280;m.encoding='32FC1';m.data=d.tobytes();return m
 def test_flat(self):
  self.n.on_depth(self.image());self.assertEqual(self.events[-1][0],'GROUND_OBSERVED')
 def test_drop(self):
  self.n.on_depth(self.image(drop=True));self.assertEqual(self.events[-1][0],'CLIFF_CANDIDATE')
 def test_missing_camera_info_is_unknown(self):
  self.n.info=None;self.n.on_depth(self.image());self.assertEqual(self.events[-1][0],'UNKNOWN')
 def test_missing_tf_is_unknown(self):
  self.n.set_parameters([Parameter('target_frame',value='missing_frame')]);self.n.on_depth(self.image());self.assertEqual(self.events[-1][0],'UNKNOWN')
 def test_wrong_frame_is_unknown(self):
  m=self.image();m.header.frame_id='camera_link';self.n.on_depth(m);self.assertEqual(self.events[-1][0],'UNKNOWN')
 def test_stale_depth_is_unknown(self):
  m=self.image();m.header.stamp.sec-=3;self.n.on_depth(m);self.assertEqual(self.events[-1][0],'UNKNOWN')
 def test_sensor_timeout_is_unknown(self):
  self.n.on_depth(self.image());self.n.last=time.monotonic()-2;self.n.on_timer();self.assertEqual(self.events[-1][0],'UNKNOWN')
 def test_timeout_when_sim_clock_paused(self):
  self.n.set_parameters([Parameter('use_sim_time',value=True)]);self.n.last=time.monotonic()-2
  end=time.monotonic()+2
  while time.monotonic()<end and not self.events:rclpy.spin_once(self.n,timeout_sec=.3)
  self.assertTrue(self.events);self.assertEqual(self.events[-1][0],'UNKNOWN')
 def test_replayed_timestamp_is_unknown(self):
  m=self.image();self.n.on_depth(m);self.n.on_depth(m);self.assertEqual(self.events[-1][0],'UNKNOWN')
if __name__=='__main__':unittest.main(verbosity=2)
