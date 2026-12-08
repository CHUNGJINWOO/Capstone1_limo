"""Design-only v1.1 receiver. No ROS, motor, network, or production trust.

Inputs named verified_* are injected test premises, NOT authentication or
Nav2 observations. Never use this model as an operational safety boundary.
"""
import json, re, threading
MAX_U64=(1<<64)-1
HEX32=re.compile(r'^[0-9a-f]{32}$')
class Invalid(ValueError): pass

def uint(v,low=0):
 if type(v) is not int or not low<=v<=MAX_U64: raise Invalid('uint64')
 return v

def parse(raw):
 def unique(pairs):
  d={}
  for k,v in pairs:
   if k in d:raise Invalid('duplicate field')
   d[k]=v
  return d
 try:
  if not isinstance(raw,str) or len(raw.encode())>65536:raise Invalid('size/type')
  x=json.loads(raw,object_pairs_hook=unique,parse_constant=lambda _: (_ for _ in ()).throw(Invalid('nonfinite')))
  if type(x) is not dict or x.get('contract_version')!='gate-status/1.1':raise Invalid('version')
  if type(x.get('gate_boot_id')) is not str or not HEX32.fullmatch(x['gate_boot_id']):raise Invalid('gate boot')
  uint(x.get('status_seq'),1);uint(x.get('fault_epoch'));uint(x.get('fault_epoch_pending'));uint(x.get('published_mono_ns'))
  if type(x.get('host_boot_id')) is not str or not HEX32.fullmatch(x['host_boot_id']):raise Invalid('host')
  if x.get('state') not in ('NORMAL','FAULT'):raise Invalid('state')
  if type(x.get('fault_latched')) is not bool or type(x.get('cmd_blocked')) is not bool:raise Invalid('bool')
  n=x.get('nav_evidence')
  if type(n) is not dict or set(n)!={'scope_version','all_idle_proven','active_uuids'}:raise Invalid('nav evidence')
  if type(n['scope_version']) is not int or n['scope_version']!=1 or type(n['all_idle_proven']) is not bool:raise Invalid('nav type')
  if type(n['active_uuids']) is not list or len(n['active_uuids'])>256 or any(type(v) is not str or not HEX32.fullmatch(v) for v in n['active_uuids']):raise Invalid('uuids')
  ch=x.get('att_challenge')
  if ch is not None:
   if type(ch) is not dict or set(ch)!={'nonce','issued_mono_ns'} or type(ch['nonce']) is not str or not HEX32.fullmatch(ch['nonce']):raise Invalid('challenge')
   uint(ch['issued_mono_ns'])
  return x
 except (ValueError,TypeError,UnicodeError,RecursionError) as exc:raise Invalid(str(exc)) from exc

class Receiver:
 def __init__(self,host_boot,namespace,restored=None):
  self.lock=threading.RLock();self.host_boot=host_boot;self.namespace=namespace
  self.high=dict((restored or {}).get('high',{}));self.boot=(restored or {}).get('boot')
  # Restart invalidates session acceptance and pending challenges, even if a
  # snapshot was present; no proof about DB rollback can be derived here.
  self.session_ready=False;self.last=None;self.received_ns=None;self.owned=dict((restored or {}).get('owned',{}));self.inflight=(restored or {}).get('inflight')
  self.challenge_used=set((restored or {}).get('challenge_used',[]));self.attested=False;self.attested_until_ns=None;self.block_reason='NO_EVIDENCE'
 def snapshot(self):
  with self.lock:return {'high':dict(self.high),'boot':self.boot,'owned':dict(self.owned),'inflight':self.inflight,'challenge_used':sorted(self.challenge_used)}
 def receive(self,raw,now_ns,*,same_host_namespace,verified_publisher):
  with self.lock:
   try:
    uint(now_ns);x=parse(raw)
    if verified_publisher is not True:raise Invalid('publisher not authenticated')
    if same_host_namespace is not True or x['host_boot_id']!=self.host_boot:raise Invalid('clock domain')
    if not 0<=now_ns-x['published_mono_ns']<=500_000_000:raise Invalid('freshness')
    boot=x['gate_boot_id'];seq=x['status_seq']
    if self.boot is not None and boot!=self.boot:
     self.last=None;self.session_ready=False;self.attested=False;self.block_reason='BOOT_CHANGED';return False
    if seq<=self.high.get(boot,0):raise Invalid('sequence')
    self.boot=boot;self.high[boot]=seq;self.last=x;self.received_ns=now_ns
    self.session_ready=True;self.attested=False;self.block_reason=None
    return True
   except Invalid:
    self.last=None;self.session_ready=False;self.attested=False;self.block_reason='UNVERIFIED';return False
 def verify_attestation(self,record,public_key,now_ns):
  # Distinct signed bytes and verified Gate status challenge; cryptography is
  # really exercised, but key authorization is only a supplied test premise.
  with self.lock:
   try:
    uint(now_ns)
    if self.last is None or type(record) is not dict or set(record)!={'gate_boot_id','nonce','status_seq','agent_boot_id','signature'}:return False
    ch=self.last.get('att_challenge')
    if type(ch) is not dict or record['gate_boot_id']!=self.boot or record['nonce']!=ch['nonce'] or record['nonce'] in self.challenge_used or type(record['status_seq']) is not int or record['status_seq']!=self.last['status_seq'] or record['agent_boot_id']!='synthetic-agent-session':return False
    if not 0<=now_ns-ch['issued_mono_ns']<=1_000_000_000:return False
    if type(record['signature']) is not bytes or len(record['signature'])!=64:return False
    public_key.verify(record['signature'],('gate-att/1.1|'+self.boot+'|'+record['nonce']+'|'+str(record['status_seq'])+'|'+record['agent_boot_id']).encode('ascii'))
    self.challenge_used.add(record['nonce']);self.attested=True;self.attested_until_ns=ch['issued_mono_ns']+1_000_000_000;return True
   except Exception:return False
 def terminal(self,uuid,*,verified_terminal):
  with self.lock:
   if uuid not in self.owned or verified_terminal is not True:return False
   self.owned[uuid]='TERMINAL';return True
 def cancel_ack(self,uuid):
  with self.lock:return uuid in self.owned # acknowledgement is not terminal
 def admitted(self,now_ns,*,verified_nav_observation):
  with self.lock:
   if type(now_ns) is not int or not self.session_ready or self.last is None:return False
   x=self.last;n=x['nav_evidence']
   return bool(0<=now_ns-self.received_ns<=500_000_000 and self.attested and self.attested_until_ns is not None and now_ns<=self.attested_until_ns and verified_nav_observation is True and x['state']=='NORMAL' and x['fault_latched'] is False and x['cmd_blocked'] is False and x['fault_epoch_pending']==0 and n['all_idle_proven'] is True and not n['active_uuids'] and all(v=='TERMINAL' for v in self.owned.values()))
 def submit(self,now_ns,*,verified_nav_observation):
  # Model only: lock serializes local checks and local reservation, not external
  # Gate fault delivery, DDS network, Nav2, duplicated processes or motor path.
  with self.lock:
   if not self.admitted(now_ns,verified_nav_observation=verified_nav_observation):return False
   self.inflight=(self.boot,self.last['fault_epoch'],self.last['status_seq']);return True
 def cancel_targets(self,now_ns):
  with self.lock:
   bad=(self.last is None or not self.session_ready or type(now_ns) is not int or self.received_ns is None or now_ns-self.received_ns<0 or now_ns-self.received_ns>1_000_000_000 or not self.attested or self.attested_until_ns is None or now_ns>self.attested_until_ns)
   if self.last is not None:
    bad=bad or self.last['state']!='NORMAL' or self.last['fault_latched'] or self.last['cmd_blocked'] or self.last['fault_epoch_pending']!=0
    if self.inflight is not None:bad=bad or (self.boot,self.last['fault_epoch'])!=self.inflight[:2]
   return [u for u,state in self.owned.items() if state!='TERMINAL'] if bad else []
