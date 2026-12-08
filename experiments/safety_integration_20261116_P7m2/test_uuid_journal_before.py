"""Read-only Agent stub regression: durable UUID must precede Action submission."""
import sys,unittest
from pathlib import Path
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'fleet_control/tests'))
import test_agent_safety_v1 as fixture
class Test(unittest.TestCase):
 def test_intent_contains_uuid_and_uncertainty_before_send(self):
  r=fixture._make_ready_robot();records=[];r.on_command_meta=lambda cid,**kw:records.append((cid,kw))
  r.start_navigate(fixture._make_cmd(sc=fixture._valid_safety_context()),lambda *args:None);r._run_tasks()
  self.assertEqual(len(r.nav.sent_goals),1)
  self.assertTrue(any(x.get('goal_uuid') and x.get('submission_uncertainty')=='MAY_HAVE_SENT' for _,x in records),records)
if __name__=='__main__':unittest.main(verbosity=2)
