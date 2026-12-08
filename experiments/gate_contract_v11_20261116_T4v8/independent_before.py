"""Independent v1 behavior probes; deliberately tests safety properties rather than v1 vectors."""
import importlib.util,json
from pathlib import Path
root=Path(__file__).resolve().parents[2];path=root/'experiments/safety_chain_fix_20261113/tools/gate_state_contract_v1.py'
spec=importlib.util.spec_from_file_location('v1_reference',path);v1=importlib.util.module_from_spec(spec);spec.loader.exec_module(v1)
data=json.loads((root/'experiments/safety_chain_fix_20261113/docs/GATE_STATE_CONTRACT_V1_VECTORS_20261116.json').read_text())
def fresh():return v1.Receiver(data['receiver_host_boot_id'],data['pubkeys'])
def message(seq=1,t=10.,**kw):return v1.msg(v1.A,seq,t,**kw)
def result(name,detected,detail):print(json.dumps({'case':name,'v1_safety':'FAIL' if detected else 'NOT_REPRODUCED','detail':detail}))
a=fresh();a.status(10.,message(),['writer']);a.admit(10.01);a.goal('u','ACTIVE');a.status(10.02,message(seq=2,t=10.02,pending=1),['writer']);c,_=a.cancel(10.03);result('pending_without_cancel',not c,c)
a=fresh();a.status(10.,message(),['writer']);a.admit(10.01);ctx={'gate_boot_id':v1.A,'fault_epoch':3};a.status(10.02,message(seq=2,t=10.02,state='FAULT'),['writer']);c=a.command_context_ok(ctx);result('fault_before_send',c,c)
a=fresh();a.status(10.,message(),['writer']);b=v1.Receiver(data['receiver_host_boot_id'],data['pubkeys'],persisted=a.persisted());c=b.status(10.1,message(),['writer']);result('restart_sequence_replay',c=='ACCEPT',c)
a=fresh();m=message();m['status_seq']=2**64;c=a.status(10.,m,['writer']);result('u64_overflow',c=='ACCEPT',c)
a=fresh();m=message();m['nav_evidence']=[]
try:c=a.status(10.,m,['writer']);result('malformed_nav_evidence',c=='ACCEPT',c)
except Exception as e:result('malformed_nav_evidence',True,type(e).__name__)
# A verified-status argument is absent; a valid signed response is supplied by the caller.
vec=next(x for x in data['vectors'] if x['id']=='V26');att=next(x for x in vec['events'] if x['type']=='attestation')
a=v1.Receiver(data['receiver_host_boot_id'],data['pubkeys'],require_attestation=True,persisted=vec['persisted']);m=message(t=11.);m['gate_boot_id']=v1.B;a.status(11.,m,['writer']);c=a.attestation(11.5,att['att'],att['challenge'],att['challenge_t']);result('unissued_gate_challenge',c=='ACCEPT_ATT',c)
