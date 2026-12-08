import unittest
import numpy as np
from cliff_core import depth_to_points, observe

class CliffTests(unittest.TestCase):
 def test_16uc1_mm(self):
  a=np.full((2,2),1000,dtype='<u2'); p=depth_to_points(a.tobytes(),2,2,4,'16UC1',False,1,1,0,0,1);self.assertTrue(np.allclose(p[:,2],1))
 def test_32fc1_invalid_not_free(self):
  a=np.array([[float('nan'),float('inf')],[0,1]],dtype='<f4');p=depth_to_points(a.tobytes(),2,2,8,'32FC1',False,1,1,0,0,1);self.assertEqual(len(p),1);self.assertEqual(observe(np.empty((0,3)))['state'],'UNKNOWN')
 def test_observed_drop(self):
  g=np.array([[.3,(-.1 if i%2 else .1),0] for i in range(10)]);d=np.array([[.8,(-.1 if i%2 else .1),-.2] for i in range(10)]);r=observe(np.vstack((g,d)));self.assertEqual(r['state'],'CLIFF_CANDIDATE');self.assertAlmostEqual(r['nearest_drop_x_m'],.8)
 def test_flat_ground(self):
  p=np.array([[x,y,0] for x in (.3,.95) for y in (-.1,.1) for _ in range(6)]);self.assertEqual(observe(p)['state'],'GROUND_OBSERVED')
 def test_dropout_is_unknown(self):
  p=np.array([[.3,y,0] for y in (-.1,.1) for _ in range(6)]);self.assertEqual(observe(p)['state'],'UNKNOWN')
 def test_unseen_far_ground_is_unknown(self):
  p=np.array([[x,y,0] for x in (.3,.64) for y in (-.1,.1) for _ in range(6)]);self.assertEqual(observe(p)['state'],'UNKNOWN')
 def test_no_ground_support_is_unknown(self):
  p=np.array([[.8,0,-.3] for _ in range(20)]);self.assertEqual(observe(p)['state'],'UNKNOWN')
 def test_invalid_image(self):
  with self.assertRaises(ValueError):depth_to_points(b'',4,4,8,'16UC1',False,1,1,0,0)
 def test_big_endian(self):
  a=np.array([[1500]],dtype='>u2');self.assertAlmostEqual(depth_to_points(a.tobytes(),1,1,2,'16UC1',True,1,1,0,0,1)[0,2],1.5,places=6)
if __name__=='__main__':unittest.main(verbosity=2)
