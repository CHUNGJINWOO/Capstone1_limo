"""Independent test assertions over the v1.1 design-only model."""
import copy,json,unittest
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from receiver_v11 import Receiver,parse,Invalid
H='a'*32;G='b'*32;N='c'*32;U='d'*32;T=1_000_000_000
KEY=Ed25519PrivateKey.from_private_bytes(bytes(range(32))) # deterministic TEST KEY ONLY
def msg():return {'contract_version':'gate-status/1.1','gate_boot_id':G,'status_seq':1,'fault_epoch':1,'fault_epoch_pending':0,'published_mono_ns':T,'host_boot_id':H,'state':'NORMAL','fault_latched':False,'cmd_blocked':False,'nav_evidence':{'scope_version':1,'all_idle_proven':True,'active_uuids':[]},'att_challenge':{'nonce':N,'issued_mono_ns':T}}
def wire(m):return json.dumps(m)
def sig(boot=G,nonce=N,seq=1,agent='synthetic-agent-session'):return {'gate_boot_id':boot,'nonce':nonce,'status_seq':seq,'agent_boot_id':agent,'signature':KEY.sign(('gate-att/1.1|'+boot+'|'+nonce+'|'+str(seq)+'|'+agent).encode())}
def ready():
 r=Receiver(H,'test-ns');assert r.receive(wire(msg()),T,same_host_namespace=True,verified_publisher=True);assert r.verify_attestation(sig(),KEY.public_key(),T);return r
class Tests(unittest.TestCase):
 def test_six_common_scenario_vectors(self):
  vectors=json.loads((Path(__file__).with_name('vectors_v11.json')).read_text())['scenarios']
  self.assertEqual(len(vectors),6)
  for vector in vectors:
   with self.subTest(id=vector['id']):getattr(self,vector['assertion'])()
 def test_common_input_vectors(self):
  cases=json.loads((Path(__file__).with_name('vectors_v11.json')).read_text())['cases']
  for v in cases:
   with self.subTest(id=v['id']):
    m=msg()
    if v.get('remove'):m.pop(v['field'])
    else:m[v['field']]=v['value']
    with self.assertRaises(Invalid):parse(wire(m))
    r=ready();self.assertFalse(r.receive(wire(m),T,same_host_namespace=True,verified_publisher=True));self.assertFalse(r.admitted(T,verified_nav_observation=True))
 def test_duplicate_json_fields(self):
  m=wire(msg());bad=m[:-1]+',"status_seq":2}'
  with self.assertRaises(Invalid):parse(bad)
  r=ready();self.assertFalse(r.receive(bad,T,same_host_namespace=True,verified_publisher=True))
  nested=wire(msg()).replace('"scope_version": 1','"scope_version": 1, "scope_version": 1')
  with self.assertRaises(Invalid):parse(nested)
 def test_integer_field_type_cross_product(self):
  for field in ('status_seq','fault_epoch','fault_epoch_pending','published_mono_ns'):
   for value in (True,1.0,'1',None,-1,2**64):
    with self.subTest(field=field,value=value):
     m=msg();m[field]=value
     with self.assertRaises(Invalid):parse(wire(m))
 def test_pending_cancels_owned_not_external(self):
  r=ready();self.assertTrue(r.submit(T,verified_nav_observation=True));r.owned[U]='ACTIVE'
  m=msg();m['status_seq']=2;m['fault_epoch_pending']=1
  self.assertTrue(r.receive(wire(m),T,same_host_namespace=True,verified_publisher=True));self.assertEqual(r.cancel_targets(T),[U]);self.assertFalse(r.submit(T,verified_nav_observation=True))
  self.assertTrue(r.cancel_ack(U));self.assertEqual(r.owned[U],'ACTIVE');self.assertFalse(r.admitted(T,verified_nav_observation=True))
 def test_fault_after_admission_before_submit(self):
  r=ready();self.assertTrue(r.admitted(T,verified_nav_observation=True))
  m=msg();m.update(status_seq=2,state='FAULT',fault_latched=True,cmd_blocked=True)
  self.assertTrue(r.receive(wire(m),T,same_host_namespace=True,verified_publisher=True));self.assertFalse(r.submit(T,verified_nav_observation=True))
 def test_duplicate_seq_after_restart(self):
  r=ready();r2=Receiver(H,'test-ns',restored=r.snapshot())
  self.assertFalse(r2.receive(wire(msg()),T,same_host_namespace=True,verified_publisher=True));self.assertFalse(r2.submit(T,verified_nav_observation=True))
 def test_active_goal_restored_after_restart(self):
  r=ready();r.owned[U]='ACTIVE';r2=Receiver(H,'test-ns',restored=r.snapshot());m=msg();m['status_seq']=2
  self.assertTrue(r2.receive(wire(m),T,same_host_namespace=True,verified_publisher=True));self.assertFalse(r2.verify_attestation(sig(seq=2),KEY.public_key(),T))
  fresh='e'*32;m['status_seq']=3;m['att_challenge']['nonce']=fresh
  self.assertTrue(r2.receive(wire(m),T,same_host_namespace=True,verified_publisher=True));self.assertTrue(r2.verify_attestation(sig(nonce=fresh,seq=3),KEY.public_key(),T));self.assertFalse(r2.submit(T,verified_nav_observation=True));self.assertFalse(r2.terminal(U,verified_terminal=False))
 def test_unpublished_challenge_denied(self):
  r=Receiver(H,'test-ns');m=msg();m.pop('att_challenge');self.assertTrue(r.receive(wire(m),T,same_host_namespace=True,verified_publisher=True));self.assertFalse(r.verify_attestation(sig(),KEY.public_key(),T));self.assertFalse(r.submit(T,verified_nav_observation=True))
 def test_attestation_structure_signature_and_reuse(self):
  r=ready();self.assertFalse(r.verify_attestation(sig(),KEY.public_key(),T))
  r=Receiver(H,'test-ns');self.assertTrue(r.receive(wire(msg()),T,same_host_namespace=True,verified_publisher=True))
  for value in ({}, {'gate_boot_id':G,'nonce':N,'signature':'bad'}, {'gate_boot_id':G,'nonce':N,'signature':bytes(64)}):self.assertFalse(r.verify_attestation(value,KEY.public_key(),T))
  self.assertFalse(r.verify_attestation(sig(seq=2),KEY.public_key(),T))
  self.assertFalse(r.verify_attestation(sig(agent='other-session'),KEY.public_key(),T))
  self.assertFalse(r.verify_attestation(sig(),KEY.public_key(),T+1_000_000_001))
 def test_attestation_and_nonce_do_not_prove_idle(self):
  r=ready();self.assertFalse(r.submit(T,verified_nav_observation=False))
  r.owned[U]='ACTIVE';self.assertFalse(r.submit(T,verified_nav_observation=True));self.assertFalse(r.terminal(U,verified_terminal=False));self.assertTrue(r.terminal(U,verified_terminal=True));self.assertTrue(r.submit(T,verified_nav_observation=True))
 def test_boot_change_latches_unreconciled(self):
  r=ready();m=msg();m['gate_boot_id']='e'*32
  self.assertFalse(r.receive(wire(m),T,same_host_namespace=True,verified_publisher=True));self.assertFalse(r.submit(T,verified_nav_observation=True))
  self.assertFalse(r.receive(wire(msg()),T,same_host_namespace=True,verified_publisher=True))
 def test_clock_domain_freshness_and_auth(self):
  for at,same,auth in [(T+500_000_001,True,True),(T-1,True,True),(T,False,True),(T,True,False)]:
   with self.subTest(at=at,same=same,auth=auth):self.assertFalse(Receiver(H,'test-ns').receive(wire(msg()),at,same_host_namespace=same,verified_publisher=auth))
 def test_expired_goal_cancel_and_no_new_admission(self):
  r=ready();self.assertTrue(r.submit(T,verified_nav_observation=True));r.owned[U]='ACTIVE'
  self.assertFalse(r.admitted(T+1_000_000_001,verified_nav_observation=True));self.assertEqual(r.cancel_targets(T+1_000_000_001),[U])
if __name__=='__main__':unittest.main(verbosity=2)
