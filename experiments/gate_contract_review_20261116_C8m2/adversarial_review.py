"""Independent adversarial probes of the design-only Receiver; no robot or ROS."""
import copy,importlib.util,json
from pathlib import Path
root=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('reference',root/'experiments/safety_chain_fix_20261113/tools/gate_state_contract_v1.py')
r=importlib.util.module_from_spec(spec);spec.loader.exec_module(r)
v=json.loads((root/'experiments/safety_chain_fix_20261113/docs/GATE_STATE_CONTRACT_V1_VECTORS_20261116.json').read_text())
def receiver():return r.Receiver(v['receiver_host_boot_id'],v['pubkeys'])
def message(seq=1,t=10.,**kw):return r.msg(r.A,seq,t,**kw)
def emit(name,unsafe,detail):print(json.dumps({'case':name,'safety_result':'FAIL' if unsafe else 'PASS','details':detail},ensure_ascii=False))
# All expectations below are independent safety properties, not vector expect_* values.
x=receiver();x.status(10.,message(),['gid-A']);x.admit(10.01);x.goal('goal-1','ACTIVE')
x.status(10.02,message(seq=2,t=10.02,pending=1),['gid-A'])
cancel,why=x.cancel(10.03);emit('active_goal_pending_must_cancel',not cancel,{'cancel':cancel,'reason':why})
x=receiver();x.status(10.,message(),['gid-A']);x.admit(10.01)
ctx={'gate_boot_id':r.A,'fault_epoch':3};x.status(10.02,message(seq=2,t=10.02,state='STALL_LATCHED'),['gid-A'])
ok=x.command_context_ok(ctx);emit('send_time_fault_must_recheck',ok,{'command_allowed':ok})
x=receiver();first=x.status(10.,message(),['gid-A']);snap=x.persisted();y=r.Receiver(v['receiver_host_boot_id'],v['pubkeys'],persisted=copy.deepcopy(snap))
again=y.status(10.1,message(),['gid-A']);emit('same_sequence_after_receiver_restart',again=='ACCEPT',{'first':first,'after_restart':again,'same_seq':1})
x=receiver();x.challenge(9.9,'nonce-1');a=message(seq=1,t=10.,mono=None,echo='nonce-1',host_boot_id='other');b=message(seq=2,t=10.1,mono=None,echo='nonce-1',host_boot_id='other')
one=x.status(10.,a,['gid-A']);two=x.status(10.1,b,['gid-A']);print(json.dumps({'case':'freshness_nonce_reuse','safety_result':'POLICY_UNSPECIFIED','details':{'first':one,'second':two}},ensure_ascii=False))
x=receiver();m=message();m['status_seq']=2**64;got=x.status(10.,m,['gid-A']);emit('uint64_overflow',got=='ACCEPT',{'status':got})
x=receiver();m=message();m['nav_evidence']='not-an-object'
try:got=x.status(10.,m,['gid-A']);emit('malformed_nav_evidence_fails_closed',got=='ACCEPT',{'status':got})
except Exception as e:emit('malformed_nav_evidence_fails_closed',True,{'exception':type(e).__name__,'message':str(e)})
# Signed test fixture is valid, but the function caller supplies the 'current' challenge
# independently of any verified status message.
vec=next(z for z in v['vectors'] if z['id']=='V26');event=next(e for e in vec['events'] if e['type']=='attestation')
x=r.Receiver(v['receiver_host_boot_id'],v['pubkeys'],require_attestation=True,persisted=copy.deepcopy(vec['persisted']))
msg=message(seq=1,t=11.);msg['gate_boot_id']=r.B
initial=x.status(11.,msg,['gid-B'])  # no att_challenge in authenticated/accepted message
accepted=x.attestation(11.5,event['att'],event['challenge'],event['challenge_t'])
emit('attestation_challenge_not_bound_to_verified_status',accepted=='ACCEPT_ATT',{'status':initial,'attestation':accepted,'verified_status_has_challenge':'att_challenge' in msg})
