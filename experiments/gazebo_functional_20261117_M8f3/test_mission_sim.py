import unittest
from mission_sim import Scheduler
class Tests(unittest.TestCase):
 def test_queued_priority_and_fifo(self):
  s=Scheduler();s.submit('e','EXPLORE');s.submit('r','RMF');s.submit('w','WEB');self.assertEqual(s.dispatch().id,'w')
 def test_cancel_waits_for_terminal(self):
  s=Scheduler();s.submit('e','EXPLORE');s.dispatch();s.bind('e','synthetic-parent','synthetic-child');s.submit('w','WEB');s.cancel('e');self.assertIsNone(s.dispatch())
  with self.assertRaises(ValueError):s.terminal('e','wrong','synthetic-child','CANCELED')
  s.terminal('e','synthetic-parent','synthetic-child','CANCELED');self.assertEqual(s.dispatch().id,'w')
 def test_duplicate_id_conflict(self):
  s=Scheduler();self.assertIs(s.submit('x','RMF'),s.submit('x','RMF'))
  with self.assertRaises(ValueError):s.submit('x','WEB')
 def test_no_automatic_preemption(self):
  s=Scheduler();s.submit('e','EXPLORE');s.dispatch();s.submit('w','WEB');self.assertIsNone(s.dispatch());self.assertEqual(s.active.id,'e')
if __name__=='__main__':unittest.main(verbosity=2)
