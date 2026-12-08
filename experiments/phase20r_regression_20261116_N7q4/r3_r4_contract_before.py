"""R3/R4 server-only reproduction: no ROS, sockets, or hardware."""
import sys, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
from fleet_server.db import DB
from fleet_server.service import Fleet, ApiError
from fleet_server.auth import Principal

GOAL = {'frame_id':'map','x':1.,'y':2.,'yaw_rad':0.}
class ContractTests(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory(); self.db=DB(str(Path(self.temp.name)/'test.db'))
  self.f=Fleet(self.db,SimpleNamespace(offline_after_s=10,command_ttl_s=120,resend_after_s=.1))
  self.f.hello('r',{'boot_id':'b','protocol_version':2}); self.f.robots['r']['reconciled']=True
 def tearDown(self):self.db.c.close();self.temp.cleanup()
 def state(self,status):
  return {'safety_gate':{'status':status,'fault_latched':status!='NORMAL','fault_epoch':1},'execution':{'active':None,'nav2_goals':{'known':True,'active_count':0}},'operation_mode':'NAVIGATION','map_epoch':1,'localization_epoch':1}
 def test_r3_mission_during_latch_is_rejected(self):
  self.f.ingest_state('r',1,self.state('FAILSAFE_SENSOR_TIMEOUT'),'b')
  with self.assertRaises(ApiError): self.f.create_mission('r','navigate_to_pose',GOAL,'r3')
 def test_r4_recovery_must_not_dispatch_preexisting_queue(self):
  self.f.ingest_state('r',1,self.state('NORMAL'),'b')
  self.f.robots['r']['reconciliation_required']=True
  m,_=self.f.create_mission('r','navigate_to_pose',GOAL,'r4')
  self.db.x('INSERT INTO meta(k,v) VALUES(?,?)',('reconciliation_block:r','unknown'))
  self.f.recover_robot_block('r',Principal('admin','admin'),'verified no active goal')
  self.assertEqual(self.db.q('SELECT * FROM commands WHERE mission_id=?',(m['mission_id'],)),[])

if __name__ == '__main__':
 unittest.main(verbosity=2)
