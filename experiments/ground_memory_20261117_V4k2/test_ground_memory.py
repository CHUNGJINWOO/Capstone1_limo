import json,os,tempfile,unittest
import numpy as np
from ground_memory import GroundMemory

class Tests(unittest.TestCase):
 def setUp(self):self.m=GroundMemory();self.pose=(0.,0.,0.);self.align=(0.,0.,0.)
 def add(self,stamp,z=-.3,x=.3,y=.07,pose=None):return self.m.update(stamp,pose or self.pose,.02,.04,np.array([[x,y,z]]*6),0.,self.align)
 def test_risk_retained_after_new_ground(self):
  self.add(1);self.add(2,0);self.assertTrue(next(iter(self.m.cells.values()))['risk'])
 def test_unobserved_never_clear(self):self.assertEqual(self.m.wheel_sweep(self.pose)['state'],'UNKNOWN')
 def test_risk_ahead(self):
  self.add(1);self.assertEqual(self.m.wheel_sweep(self.pose,distance=.3)['state'],'RISK_OVERLAP')
 def test_turn_changes_wheel_path(self):
  self.add(1,x=.07,y=.3);self.assertEqual(self.m.wheel_sweep(self.pose,distance=.3,turn=1.57079632679)['state'],'RISK_OVERLAP')
 def test_nonfinite_depth_is_not_ground(self):
  self.m.update(1,self.pose,.02,.04,np.array([[float('nan'),0,0]]),0,self.align);self.assertEqual(len(self.m.cells),0)
 def test_unknown_uncertainty_fail_closed(self):
  self.m.update(1,self.pose,0.,.04,np.array([[.3,0,0]]*6),0,self.align);self.assertEqual(self.m.invalid_reason,'localization_uncertain')
 def test_pose_jump_latches(self):
  self.add(1);self.add(2,pose=(1.,0.,0.));self.assertEqual(self.m.invalid_reason,'pose_jump');self.assertEqual(self.m.wheel_sweep(self.pose)['state'],'UNKNOWN')
 def test_map_alignment_jump_latches(self):
  self.add(1);self.m.update(2,self.pose,.02,.04,np.array([[.3,0,0]]*6),0,(1,0,0));self.assertEqual(self.m.invalid_reason,'map_alignment_jump')
 def test_repeated_stamp_latches(self):self.add(1);self.add(1);self.assertEqual(self.m.invalid_reason,'stamp_nonmonotonic')
 def test_snapshot_roundtrip_and_no_overwrite(self):
  self.add(1)
  with tempfile.TemporaryDirectory() as d:
   p=os.path.join(d,'map.json');self.m.save(p,{'id':'a'});v=GroundMemory.load(p,{'id':'a'});self.assertTrue(next(iter(v.cells.values()))['risk'])
   with self.assertRaises(FileExistsError):self.m.save(p,{'id':'a'})
   with self.assertRaises(ValueError):GroundMemory.load(p,{'id':'b'})
   x=json.load(open(p));x['payload']['cells'][0]['risk']=False;open(p,'w').write(json.dumps(x))
   with self.assertRaises(ValueError):GroundMemory.load(p,{'id':'a'})
 def test_no_map_tf(self):
  self.m.update(1,self.pose,.02,.04,np.array([[.3,0,0]]*6),0,None);self.assertEqual(self.m.invalid_reason,'map_odom_unavailable')
 def test_limit_invalidates(self):
  self.m.max_cells=1;self.add(1,x=.3);self.add(2,x=.5);self.assertEqual(self.m.invalid_reason,'memory_limit')
if __name__=='__main__':unittest.main(verbosity=2)
