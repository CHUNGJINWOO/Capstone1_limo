import os, shutil, sqlite3, tempfile, time, unittest
from fence import Fence

class Tests(unittest.TestCase):
 def test_attestation_and_old_generation(self):
  with tempfile.TemporaryDirectory() as d:
   path=d+'/db';f=Fence(path);e=f.epoch;gen=('gate-a',1,2,3,4)
   good={'synthetic':True,'expires':time.monotonic()+20,'generation':list(gen)}
   self.assertEqual(f.reserve(e,None,gen),'NO_ATTESTATION')
   self.assertEqual(f.reserve(e,{'synthetic':True,'expires':time.monotonic()-1,'generation':list(gen)},gen),'EXPIRED')
   for i in range(len(gen)):
    changed=list(gen);changed[i]='changed'
    self.assertEqual(f.reserve(e,dict(good,generation=changed),gen),'GENERATION_MISMATCH')
   self.assertEqual(f.reserve(e,good,gen),'OK')
   self.assertTrue(f.accept(e,'old-uuid'));f.close()
   self.assertEqual(f.admit(e,good,gen),'NOT_OWNER')
   next=Fence(path);self.assertGreater(next.epoch,e)
   self.assertEqual(next.admit(next.epoch,good,gen),'RECONCILIATION_REQUIRED')
   self.assertEqual(next.admit(e,good,gen),'NOT_OWNER')
   self.assertFalse(next.accept(e,'late'));self.assertFalse(next.terminal(e,'old-uuid'))
   self.assertEqual(next.state()[3],'old-uuid');next.close()
 def test_failed_transaction_rolls_back(self):
  with tempfile.TemporaryDirectory() as d:
   f=Fence(d+'/db');e=f.epoch
   f.db.execute('BEGIN IMMEDIATE');f.db.execute('UPDATE state SET epoch=epoch+20');f.db.execute('ROLLBACK')
   self.assertEqual(f.state()[0],e);f.close()
 def test_generation_rollback_is_not_detected(self):
  # Explicit vulnerability demonstration: restoring an old DB can repeat a fencing generation.
  with tempfile.TemporaryDirectory() as d:
   path=d+'/db';f=Fence(path);f.close();shutil.copyfile(path,path+'.old')
   f=Fence(path);old_epoch=f.epoch;f.close();shutil.copyfile(path+'.old',path)
   f=Fence(path);self.assertEqual(f.epoch,old_epoch);f.close()
   print('SECURITY_FAIL database_snapshot_rollback_reuses_generation',flush=True)

if __name__=='__main__':unittest.main(verbosity=2)
