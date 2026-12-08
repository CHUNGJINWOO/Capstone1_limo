"""SIM_ONLY in-memory scheduling model; no ROS or authority over a robot.

Demonstration policy: WEB > RMF > EXPLORE for queued requests only.
Not an approved operational priority, preemption, or source authentication policy.
"""
from dataclasses import dataclass

PRIORITY={'WEB':0,'RMF':1,'EXPLORE':2}
@dataclass
class Mission:
 id:str
 owner:str
 seq:int
 state:str='QUEUED'
 parent:str|None=None
 child:str|None=None

class Scheduler:
 def __init__(self):self.items={};self.active=None;self.seq=0
 def submit(self,id,owner):
  if owner not in PRIORITY or not id:raise ValueError('invalid mission')
  if id in self.items:
   if self.items[id].owner!=owner:raise ValueError('identity conflict')
   return self.items[id]
  self.seq+=1;self.items[id]=Mission(id,owner,self.seq);return self.items[id]
 def dispatch(self):
  if self.active:return None
  queue=[m for m in self.items.values() if m.state=='QUEUED']
  if not queue:return None
  m=min(queue,key=lambda m:(PRIORITY[m.owner],m.seq));m.state='EXECUTING';self.active=m;return m
 def bind(self,id,parent,child):
  m=self.items[id]
  if m is not self.active or not parent or not child or parent==child or m.parent or m.child:raise ValueError('bad binding')
  m.parent=parent;m.child=child
 def cancel(self,id):
  m=self.items[id]
  if m.state=='QUEUED':m.state='CANCELED'
  elif m.state=='EXECUTING':m.state='CANCEL_REQUESTED'
 def terminal(self,id,parent,child,result):
  m=self.items[id]
  if m is not self.active or (m.parent,m.child)!=(parent,child) or result not in ('SUCCEEDED','CANCELED','ABORTED'):raise ValueError('terminal mismatch')
  m.state=result;self.active=None
