"""Test-only, cooperative single-host fence; not a Nav2 or Gate safety system."""
import fcntl, math, os, sqlite3, time

class Fence:
 def __init__(self,path,robot='r'):
  self.path=path;self.robot=robot;self.fd=os.open(path+'.lock',os.O_CREAT|os.O_RDWR,0o600)
  try:fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
  except BlockingIOError:os.close(self.fd);self.fd=None;raise RuntimeError('LOCKED')
  try:
   self.db=sqlite3.connect(path,isolation_level=None,timeout=3,check_same_thread=False)
   self.db.execute('PRAGMA synchronous=FULL')
   self.db.execute('CREATE TABLE IF NOT EXISTS state(robot TEXT PRIMARY KEY, epoch INTEGER NOT NULL, active INTEGER NOT NULL, recon INTEGER NOT NULL, uuid TEXT)')
   self.db.execute('BEGIN IMMEDIATE')
   self.db.execute('INSERT OR IGNORE INTO state VALUES (?,0,0,0,NULL)',(robot,))
   self.db.execute('UPDATE state SET epoch=epoch+1,recon=CASE WHEN active=1 THEN 1 ELSE recon END WHERE robot=?',(robot,))
   self.epoch=self.db.execute('SELECT epoch FROM state WHERE robot=?',(robot,)).fetchone()[0]
   self.db.execute('COMMIT')
  except Exception:
   if hasattr(self,'db') and self.db.in_transaction:self.db.execute('ROLLBACK')
   self.close();raise

 def state(self):return self.db.execute('SELECT epoch,active,recon,uuid FROM state WHERE robot=?',(self.robot,)).fetchone()
 def owns(self,epoch):return self.fd is not None and self.epoch==epoch and self.state()[0]==epoch
 def admit(self,epoch,att,expected):
  if not self.owns(epoch):return 'NOT_OWNER'
  if not isinstance(att,dict):return 'NO_ATTESTATION'
  if att.get('synthetic') is not True:return 'UNTRUSTED_SYNTHETIC'
  if type(att.get('expires')) not in (int,float) or not math.isfinite(att['expires']) or time.monotonic()>=att['expires']:return 'EXPIRED'
  if att.get('generation')!=list(expected):return 'GENERATION_MISMATCH'
  _,active,recon,_=self.state()
  if active or recon:return 'RECONCILIATION_REQUIRED'
  return 'OK'
 def reserve(self,epoch,att,expected):
  self.db.execute('BEGIN IMMEDIATE')
  try:
   result=self.admit(epoch,att,expected)
   if result=='OK':self.db.execute('UPDATE state SET active=1,uuid=NULL WHERE robot=?',(self.robot,))
   self.db.execute('COMMIT');return result
  except Exception:self.db.execute('ROLLBACK');raise
 def accept(self,epoch,uuid):
  if not self.owns(epoch):return False
  self.db.execute('UPDATE state SET uuid=? WHERE robot=? AND active=1',(uuid,self.robot));return True
 def terminal(self,epoch,uuid):
  if not self.owns(epoch):return False
  cur=self.db.execute('UPDATE state SET active=0,recon=0 WHERE robot=? AND active=1 AND uuid=?',(self.robot,uuid))
  return cur.rowcount==1
 def close(self):
  if getattr(self,'db',None):self.db.close();self.db=None
  if self.fd is not None:fcntl.flock(self.fd,fcntl.LOCK_UN);os.close(self.fd);self.fd=None
