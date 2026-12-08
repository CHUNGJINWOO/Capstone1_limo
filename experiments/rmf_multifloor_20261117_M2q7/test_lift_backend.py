import unittest
from types import SimpleNamespace
from lift_backend import RealLiftBackend,SimRmfLiftBackend,arrival_confirmed
class TestLift(unittest.TestCase):
 def state(self, **kw):
  d=dict(lift_name='lift_1',session_id='session',current_floor='L2',motion_state=0,door_state=2,MOTION_STOPPED=0,DOOR_OPEN=2);d.update(kw);return SimpleNamespace(**d)
 def test_real_disabled(self):
  with self.assertRaises(NotImplementedError): RealLiftBackend().request('lift_1','s','L2')
 def test_explicit_sim_only(self):
  with self.assertRaises(ValueError): SimRmfLiftBackend(None)
 def test_arrival_all_evidence(self):
  kw=dict(lift_id='lift_1',session_id='session',floor='L2',fresh=True)
  self.assertTrue(arrival_confirmed(self.state(),**kw))
  for d in ({'current_floor':'L1'},{'motion_state':1},{'door_state':0},{'session_id':'old'},{'lift_name':'other'}): self.assertFalse(arrival_confirmed(self.state(**d),**kw))
  self.assertFalse(arrival_confirmed(self.state(),**dict(kw,fresh=False)))
if __name__=='__main__': unittest.main(verbosity=2)
