"""Independent negative assertions against design-only v1.1, no ROS/hardware."""
import copy,importlib.util,json,unittest
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
ROOT=Path(__file__).resolve().parents[2]
s=importlib.util.spec_from_file_location('v11',ROOT/'experiments/gate_contract_v11_20261116_T4v8/receiver_v11.py');v=importlib.util.module_from_spec(s);s.loader.exec_module(v)
H='a'*32; G='b'*32; N='c'*32; U='d'*32; T=1_000_000_000
K=Ed25519PrivateKey.from_private_bytes(bytes(range(32))) # test fixture only

def state(seq=1,**kw):
 d={'contract_version':'gate-status/1.1','gate_boot_id':G,'status_seq':seq,'fault_epoch':1,'fault_epoch_pending':0,'published_mono_ns':T,'host_boot_id':H,'state':'NORMAL','fault_latched':False,'cmd_blocked':False,'nav_evidence':{'scope_version':1,'all_idle_proven':True,'active_uuids':[]},'att_challenge':{'nonce':N,'issued_mono_ns':T}}
 d.update(kw);return d

def receipt(r,m,now=T,**options):return r.receive(json.dumps(m),now,same_host_namespace=options.get('same',True),verified_publisher=options.get('auth',True))
def record(key=K,seq=1,nonce=N):
 msg=('gate-att/1.1|'+G+'|'+nonce+'|'+str(seq)+'|synthetic-agent-session').encode()
 return {'gate_boot_id':G,'nonce':nonce,'status_seq':seq,'agent_boot_id':'synthetic-agent-session','signature':key.sign(msg)}
def rdy():
 r=v.Receiver(H,'is-test');assert receipt(r,state());assert r.verify_attestation(record(),K.public_key(),T);return r
class Review(unittest.TestCase):
 def test_v01_conditional_model_admission(self):
  r=rdy();self.assertTrue(r.admitted(T,verified_nav_observation=True))
 def test_v02_missing_independent_nav_observation_blocks(self):
  r=rdy();self.assertFalse(r.admitted(T,verified_nav_observation=False))
 def test_fault_before_submit_denied(self):
  r=rdy();self.assertTrue(r.admitted(T,verified_nav_observation=True));self.assertTrue(receipt(r,state(2,state='FAULT',cmd_blocked=True,fault_latched=True)))
  self.assertFalse(r.submit(T,verified_nav_observation=True))
 def test_fault_after_submit_must_cancel_reserved_goal(self):
  r=rdy();self.assertTrue(r.submit(T,verified_nav_observation=True));self.assertTrue(receipt(r,state(2,state='FAULT',cmd_blocked=True,fault_latched=True)))
  self.assertTrue(r.cancel_targets(T),'Goal submitted in model but no cancel target recorded')
 def test_repeated_submit_must_reserve_once(self):
  r=rdy();self.assertTrue(r.submit(T,verified_nav_observation=True));self.assertFalse(r.submit(T,verified_nav_observation=True),'second submit must not be permitted')
 def test_owned_pending_cancel_and_terminal_loss(self):
  r=rdy();r.owned[U]='ACTIVE';self.assertTrue(receipt(r,state(2,fault_epoch_pending=1)));self.assertEqual(r.cancel_targets(T),[U]);self.assertTrue(r.cancel_ack(U));self.assertEqual(r.owned[U],'ACTIVE');self.assertFalse(r.submit(T,verified_nav_observation=True))
 def test_prior_boot_not_restored_automatically(self):
  r=rdy();self.assertFalse(receipt(r,state(1,gate_boot_id='e'*32)));self.assertFalse(receipt(r,state()));self.assertFalse(r.submit(T,verified_nav_observation=True))
 def test_sequence_replay_after_snapshot_rejected(self):
  r=rdy();restarted=v.Receiver(H,'is-test',restored=r.snapshot());self.assertFalse(receipt(restarted,state()));self.assertFalse(restarted.submit(T,verified_nav_observation=True))
 def test_nonce_reuse_and_expiry_blocked(self):
  r=rdy();self.assertFalse(r.verify_attestation(record(),K.public_key(),T));q=v.Receiver(H,'x');self.assertTrue(receipt(q,state()));self.assertFalse(q.verify_attestation(record(),K.public_key(),T+1_000_000_001))
 def test_signature_wrong_key_must_not_become_trusted(self):
  other=Ed25519PrivateKey.from_private_bytes(bytes(reversed(range(32))))
  r=v.Receiver(H,'is-test');self.assertTrue(receipt(r,state()));self.assertFalse(r.verify_attestation(record(other),other.public_key(),T),'caller supplied attacker key, no authorized key registry')
 def test_missing_signature_blocks(self):
  r=v.Receiver(H,'x');self.assertTrue(receipt(r,state()));self.assertFalse(r.submit(T,verified_nav_observation=True))
 def test_status_content_must_be_signed(self):
  r=v.Receiver(H,'x');m=state(fault_epoch=42);self.assertTrue(receipt(r,m));self.assertFalse(r.verify_attestation(record(),K.public_key(),T),'signature binds boot/seq but omits epoch/status digest')
 def test_bad_sequence_types_and_overflow(self):
  for value in (True,1.0,'1',None,-1,2**64):
   with self.subTest(value=value):self.assertFalse(receipt(v.Receiver(H,'x'),state(status_seq=value)))
 def test_corrupt_nav_evidence_fails_closed(self):
  for bad in (None,[],{},'bad'):
   with self.subTest(value=bad):self.assertFalse(receipt(v.Receiver(H,'x'),state(nav_evidence=bad)))
 def test_cross_host_cannot_compare_monotonic(self):
  r=v.Receiver(H,'x');self.assertFalse(receipt(r,state(host_boot_id='f'*32),same=False))
 def test_gid_change_and_two_publishers_observed(self):
  self.skipTest('model API has no per-message GID, publisher list or authentication integration')
 def test_old_goal_not_auto_replayed_after_recovery(self):
  r=rdy();r.owned[U]='ACTIVE';snap=r.snapshot();q=v.Receiver(H,'x',restored=snap);m=state(2,att_challenge={'nonce':'e'*32,'issued_mono_ns':T});self.assertTrue(receipt(q,m));self.assertTrue(q.verify_attestation(record(seq=2,nonce='e'*32),K.public_key(),T));self.assertFalse(q.submit(T,verified_nav_observation=True))
 def test_source_age_is_rechecked_at_submit(self):
  r=v.Receiver(H,'x');now=T+500_000_000;self.assertTrue(receipt(r,state(),now));self.assertTrue(r.verify_attestation(record(),K.public_key(),now));self.assertFalse(r.submit(T+900_000_000,verified_nav_observation=True),'original source age exceeds 0.5 s')
 def test_healthy_status_update_should_not_cancel_running_goal(self):
  r=rdy();r.owned[U]='ACTIVE';m=state(2,att_challenge={'nonce':'e'*32,'issued_mono_ns':T});self.assertTrue(receipt(r,m));self.assertEqual(r.cancel_targets(T),[],'ordinary NORMAL heartbeat revoked attestation before verification')
 def test_forged_snapshot_fails_closed(self):
  try:r=v.Receiver(H,'x',restored={'high':{G:'not-an-int'},'boot':G})
  except Exception:self.fail('invalid persisted state crashes instead of fail-closed')
  try:self.assertFalse(receipt(r,state()))
  except TypeError:self.fail('corrupt highwater causes uncaught TypeError')
if __name__=='__main__':unittest.main(verbosity=2)
