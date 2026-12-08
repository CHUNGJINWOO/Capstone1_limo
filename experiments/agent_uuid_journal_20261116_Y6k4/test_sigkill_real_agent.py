"""AgentCore + RosRobot with ROS stub; no ROS transport or motor."""
import json,multiprocessing,os,signal,sys,tempfile,time,unittest
from pathlib import Path
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'fleet_control/tests'))
import test_agent_safety_v1 as f
from limo_robot_agent.core import AgentCore

def worker(path,ready,before_external=False):
 r=f._make_ready_robot();a=AgentCore('robot-1','http://invalid','',r.snapshot,r,{'boot_id':'agt-boot-1'},path,log=lambda *_:None)
 a.seen['cmd-1']={'status':'RECEIVED','detail':'test'};a._save();r.on_command_meta=a.record_command_meta
 def send(goal,feedback_callback=None,goal_uuid=None):
  if before_external:
   ready.send(True);time.sleep(30)
  with open(os.path.join(path,'external_receipt'),'w') as out:
   out.write(bytes(goal_uuid.uuid).hex());out.flush();os.fsync(out.fileno())
  ready.send(True);time.sleep(30)
 r.nav.send_goal_async=send
 r._do_nav(f._make_cmd(sc=f._valid_safety_context()),lambda *args:None)
class Test(unittest.TestCase):
 def test_kill_after_intent_before_external_send_stays_uncertain(self):
  with tempfile.TemporaryDirectory() as path:
   reader,writer=multiprocessing.Pipe();p=multiprocessing.Process(target=worker,args=(path,writer,True));p.start();writer.close()
   try:
    self.assertTrue(reader.poll(5));self.assertTrue(reader.recv());os.kill(p.pid,signal.SIGKILL);p.join(5)
    self.assertFalse(Path(path,'external_receipt').exists())
    journal=json.loads(Path(path,'robot-1_commands.json').read_text())['commands']['cmd-1']
    self.assertEqual(journal['submission_uncertainty'],'MAY_HAVE_SENT');self.assertTrue(journal['goal_uuid'])
    a=AgentCore('robot-1','http://invalid','',lambda:{},object(),{'boot_id':'new'},path,log=lambda *_:None)
    self.assertEqual(a.seen['cmd-1']['status'],'RECONCILIATION_REQUIRED')
   finally:
    if p.is_alive():p.kill();p.join()
    reader.close()
 def test_send_then_sigkill_restores_uncertain_same_uuid(self):
  with tempfile.TemporaryDirectory() as path:
   reader,writer=multiprocessing.Pipe();p=multiprocessing.Process(target=worker,args=(path,writer));p.start();writer.close()
   try:
    self.assertTrue(reader.poll(5));self.assertTrue(reader.recv());os.kill(p.pid,signal.SIGKILL);p.join(5)
    self.assertEqual(p.exitcode,-signal.SIGKILL)
    receipt=Path(path,'external_receipt').read_text();journal=json.loads(Path(path,'robot-1_commands.json').read_text())['commands']['cmd-1']
    self.assertEqual(journal['goal_uuid'],receipt);self.assertEqual(journal['submission_uncertainty'],'MAY_HAVE_SENT')
    a=AgentCore('robot-1','http://invalid','',lambda:{},object(),{'boot_id':'new'},path,log=lambda *_:None)
    self.assertEqual(a.seen['cmd-1']['status'],'RECONCILIATION_REQUIRED');self.assertEqual(a.seen['cmd-1']['goal_uuid'],receipt)
   finally:
    if p.is_alive():p.kill();p.join()
    reader.close()
if __name__=='__main__':unittest.main(verbosity=2)
