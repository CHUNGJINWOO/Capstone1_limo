"""Agent ROS stub tests: durable intent failure and mismatched acceptance."""
import sys,unittest
from pathlib import Path
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'fleet_control/tests'))
import test_agent_safety_v1 as f
class Test(unittest.TestCase):
 def test_persistence_failure_never_sends(self):
  r=f._make_ready_robot();out=[]
  def fail(*a,**k):raise OSError('injected failure')
  r.on_command_meta=fail;r._do_nav(f._make_cmd(sc=f._valid_safety_context()),lambda s,*a:out.append(s))
  self.assertEqual(r.nav.sent_goals,[]);self.assertEqual(out[-1],'RECONCILIATION_REQUIRED')
 def test_different_response_uuid_never_accepted(self):
  for accepted in (True,False):
   with self.subTest(accepted=accepted):
    r=f._make_ready_robot();out=[];r._do_nav(f._make_cmd(sc=f._valid_safety_context()),lambda s,*a:out.append(s));future=r.nav.sent_goals[0][2]
    future.requested_goal_uuid=None
    h=f.StubGoalHandle(uuid_hex='fe'*16,accepted=accepted);future.set_result(h)
    self.assertEqual(out[-1],'RECONCILIATION_REQUIRED');self.assertEqual(h.cancel_calls,0);self.assertTrue(r.active['reconciliation_required'])
if __name__=='__main__':unittest.main(verbosity=2)
