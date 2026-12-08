"""Independent v1.2 contract invariants. Mock only, no ROS/network/hardware."""
import copy,importlib.util,json,os,signal,subprocess,sys,tempfile,unittest
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('model12',ROOT/'experiments/safety_chain_fix_20261113/tools/gate_contract_v12_model.py');v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
H='a'*32;B='b'*32;U='c'*32;AB='test-agent';T=10_000_000_000;K=Ed25519PrivateKey.from_private_bytes(bytes(range(32)))
KEYS={'test':('GATE',K.public_key(),T+10**13)}
def st(seq=1,**kw):
 m={'contract_version':'gate-status/1.2','gate_boot_id':B,'status_seq':seq,'fault_epoch':1,'fault_epoch_pending':0,'published_mono_ns':T,'host_boot_id':H,'state':'NORMAL','fault_latched':False,'cmd_blocked':False,'nav_evidence':{'scope_version':1,'all_idle_proven':True,'active_uuids':[]}};m.update(kw);return m
def rx(m,x,now=T,writers=['writer']):return m.receive(json.dumps(x),now,writers=writers,verified_publisher=True,same_host_namespace=True)
def init():
 m=v.Model(H,AB,KEYS);x=st();assert rx(m,x);nonce='d'*32;m.challenge(nonce,T)
 from base64 import b64encode
 rec={'contract_version':v.AV,'kind':'GATE_STATUS','key_id':'test','gate_boot_id':B,'status_seq':1,'status_digest':v.status_digest(x),'safety_digest':v.safety_digest(x),'fault_epoch':1,'nonce':nonce,'agent_boot_id':AB};rec['sig']=b64encode(K.sign(v.canon(rec))).decode();assert m.verify_gate_attestation(rec,T);return m

def journaled():
 m=init();assert m.reserve('c1','body',T,U,verified_nav_observation=True)==U;assert m.journal_saved(U);return m

def child(path):
 m=journaled();p=Path(path);snap=json.dumps(m.snapshot()).encode()
 with (p/'journal.json').open('wb') as f:f.write(snap);f.flush();os.fsync(f.fileno())
 assert m.may_send(U,T,verified_nav_observation=True)
 # External-side effect stands in for receipt by a mock ActionServer; no ROS.
 with (p/'received').open('w') as f:f.write(U);f.flush();os.fsync(f.fileno())
 os.kill(os.getpid(),signal.SIGKILL)

class Independent(unittest.TestCase):
 def test_missing_nav_evidence_blocks(self):
  m=init();self.assertFalse(m.admitted(T,verified_nav_observation=False))
 def test_missing_attestation_blocks(self):
  m=v.Model(H,AB,KEYS);self.assertTrue(rx(m,st()));self.assertFalse(m.admitted(T,verified_nav_observation=True))
 def test_healthy_heartbeat_does_not_cancel(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertTrue(rx(m,st(2)));self.assertNotIn(U,m.cancel_targets(T))
 def test_gid_change_latches_alarm(self):
  m=init();self.assertFalse(rx(m,st(2),writers=['other']));self.assertIsNotNone(m.alarm);self.assertFalse(m.admitted(T,verified_nav_observation=True))
 def test_bad_types_denied(self):
  for val in (True,1.0,'1',None,-1,2**64):
   with self.subTest(value=val):self.assertFalse(rx(v.Model(H,AB,KEYS),st(status_seq=val)))
 def test_corrupt_nav_evidence_denied(self):
  for val in (None,[],{},'bad'):
   with self.subTest(value=val):self.assertFalse(rx(v.Model(H,AB,KEYS),st(nav_evidence=val)))
 def test_different_host_rejected(self):
  self.assertFalse(rx(v.Model(H,AB,KEYS),st(host_boot_id='f'*32)))
 def test_caller_registry_mutation_cannot_add_signer(self):
  registry=dict(KEYS);m=v.Model(H,AB,registry);registry['bad']=('GATE',K.public_key(),T+10**12);self.assertNotIn('bad',m.keys)
 def test_crash_after_external_send_before_sent_persist(self):
  with tempfile.TemporaryDirectory() as d:
   p=subprocess.run([sys.executable,__file__,'child',d],capture_output=True,timeout=10)
   self.assertEqual(p.returncode,-signal.SIGKILL,p.stderr.decode());self.assertTrue((Path(d)/'received').exists())
   saved=json.loads((Path(d)/'journal.json').read_text());self.assertEqual(saved['goals'][U]['state'],'JOURNALED')
   m=v.Model(H,AB,KEYS,restored=saved,snapshot_required=True)
   self.assertEqual(m.goals[U]['state'],'RECONCILIATION_REQUIRED','A non-SENT journal record does not prove no request was transmitted')
 def test_pending_normal_must_block_gate_output(self):
  self.assertTrue(v.physical_output_blocked(st(fault_epoch_pending=1)),'unpersisted fault epoch must not yield allowed Gate output')
 def test_second_writer_must_invalidate_admission(self):
  m=init();self.assertFalse(rx(m,st(2),writers=['writer','other']));self.assertFalse(m.admitted(T,verified_nav_observation=True),'observed two writers must immediately fence admission')
 def test_two_writers_with_owned_goal_cancel(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertFalse(rx(m,st(2),writers=['writer','other']));self.assertIn(U,m.cancel_targets(T),'two writers should signal untrusted execution evidence')
 def test_agent_reconnect_goal_response_does_not_revive(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));snap=m.snapshot();z=v.Model(H,AB,KEYS,restored=snap);self.assertEqual(z.goals[U]['state'],'RECONCILIATION_REQUIRED');self.assertFalse(z.may_send(U,T,verified_nav_observation=True))
 def test_no_goal_uuid_before_crash_has_no_submission(self):
  m=init();z=v.Model(H,AB,KEYS,restored=m.snapshot());self.assertEqual(z.goals,{})
 def test_journal_failure_does_not_allow_send(self):
  m=init();m.reserve('c1','body',T,U,verified_nav_observation=True);self.assertFalse(m.journal_saved(U,ok=False));self.assertFalse(m.may_send(U,T,verified_nav_observation=True))
 def test_same_command_returns_existing_uuid_without_second_goal(self):
  m=journaled();self.assertEqual(m.reserve('c1','body',T,'f'*32,verified_nav_observation=True),U);self.assertEqual(len(m.goals),1)
 def test_response_loss_keeps_goal_unresolved(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertTrue(m.goal_response(U,'LOST'));self.assertEqual(m.goals[U]['state'],'RESPONSE_UNKNOWN');self.assertFalse(m.admitted(T,verified_nav_observation=True))
 def test_cancel_ack_then_terminal_lost_blocks(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertTrue(m.cancel_requested(U));self.assertTrue(m.cancel_ack(U));self.assertTrue(m.terminal_lost(U));self.assertEqual(m.goals[U]['state'],'RECONCILIATION_REQUIRED');self.assertFalse(m.admitted(T,verified_nav_observation=True))
 def test_new_command_only_after_terminal(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertTrue(m.terminal(U,verified_terminal=True));self.assertEqual(m.reserve('new','newbody',T,'f'*32,verified_nav_observation=True),'f'*32)
 def test_transport_disconnect_is_explicit_execution_evidence(self):
  self.skipTest('v1.2 model exposes no server/lease transport connectivity input')
 def test_saved_before_send_restart_withdrawn_assuming_no_external_send(self):
  m=journaled();z=v.Model(H,AB,KEYS,restored=m.snapshot());self.assertEqual(z.goals[U]['state'],'WITHDRAWN')
 def test_cancel_ack_is_not_terminal(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertTrue(m.cancel_requested(U));self.assertTrue(m.cancel_ack(U));self.assertNotEqual(m.goals[U]['state'],'TERMINAL');self.assertFalse(m.admitted(T,verified_nav_observation=True))
 def test_late_acceptance_after_cancel_remains_canceling(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));m.cancel_requested(U);self.assertTrue(m.goal_response(U,'ACCEPTED'));self.assertEqual(m.goals[U]['state'],'CANCEL_REQUESTED')
 def test_command_identity_collision_fences(self):
  m=journaled();self.assertIsNone(m.reserve('c1','different',T,U,verified_nav_observation=True));self.assertIsNotNone(m.alarm)
 def test_new_goal_while_active_refused(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertIsNone(m.reserve('c2','new',T,'f'*32,verified_nav_observation=True))
 def test_replay_old_uuid_after_restart_refused(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));z=v.Model(H,AB,KEYS,restored=m.snapshot());self.assertFalse(z.may_send(U,T,verified_nav_observation=True))
 def test_gate_fault_immediate_blocks_admission_and_active_cancel(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));self.assertTrue(rx(m,st(2,state='FAULT',cmd_blocked=True,fault_latched=True)));self.assertIn(U,m.cancel_targets(T));self.assertFalse(m.admitted(T,verified_nav_observation=True))
 def test_attestation_expiry_separate_from_heartbeat_loss(self):
  m=journaled();self.assertTrue(m.may_send(U,T,verified_nav_observation=True));m.session['until_ns']=T-1;self.assertNotIn(U,m.cancel_targets(T));self.assertFalse(m.admitted(T,verified_nav_observation=True))
 def test_conflicting_snapshot_command_reference_rejected(self):
  m=journaled();snap=m.snapshot();snap['commands']['c1']['uuid']='not-a-uuid';z=v.Model(H,AB,KEYS,restored=snap);self.assertTrue(z.corrupt,'snapshot must enforce command->goal UUID linkage')
if __name__=='__main__':
 if len(sys.argv)==3 and sys.argv[1]=='child':child(sys.argv[2])
 else:unittest.main(verbosity=2)
