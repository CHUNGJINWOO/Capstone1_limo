"""EXPERIMENT ONLY: one-process owner fence, not a production safety boundary."""
import json, os, threading
from pathlib import Path
from nav2_msgs.action import NavigateToPose

class Arbiter:
    def __init__(self, client, journal, generation):
        self.client, self.journal, self.generation = client, Path(journal), tuple(generation)
        self.lock=threading.RLock(); self.active=None; self.seen={}; self.reconcile=False
        if self.journal.exists():
            data=json.loads(self.journal.read_text()); self.seen=data['seen']
            self.reconcile=bool(data['active'] or data['reconcile'])
            self.active=data['active']

    def _save(self):
        tmp=self.journal.with_suffix('.tmp')
        with open(tmp,'w') as f:
            json.dump({'active':self.active,'seen':self.seen,'reconcile':self.reconcile},f)
            f.flush(); os.fsync(f.fileno())
        os.replace(tmp,self.journal)

    def submit(self, owner, command, generation, x=0):
        with self.lock:
            if command in self.seen:
                return 'DUPLICATE' if self.seen[command]==owner else 'CONFLICT'
            if self.reconcile or self.active or tuple(generation)!=self.generation:
                return 'BLOCKED'
            self.seen[command]=owner
            self.active={'owner':owner,'command':command,'state':'RESERVED','uuid':None,'stop':False}
            self._save()
            goal=NavigateToPose.Goal(); goal.pose.pose.position.x=float(x)
            try: fut=self.client.send_goal_async(goal,feedback_callback=lambda _:None)
            except Exception:
                self.reconcile=True; self._save(); return 'UNKNOWN'
            fut.add_done_callback(self._accepted)
            return 'RESERVED'

    def _accepted(self,future):
        with self.lock:
            try: handle=future.result()
            except Exception:
                self.reconcile=True; self._save(); return
            if not self.active: self.reconcile=True; self._save(); return
            if not handle.accepted:
                self.active=None; self._save(); return
            self.active['uuid']=bytes(handle.goal_id.uuid).hex()
            self.active['state']='ACCEPTED'; self.handle=handle
            self._save()
            handle.get_result_async().add_done_callback(lambda f:self._result(bytes(handle.goal_id.uuid).hex(),f))
            if self.active['stop'] or self.reconcile:
                self.reconcile=True; self._save(); handle.cancel_goal_async()

    def stop(self, owner):
        with self.lock:
            if not self.active or self.active['owner']!=owner:return False
            self.active['stop']=True; self.active['state']='CANCEL_REQUESTED'; self._save()
            if self.active['uuid'] and hasattr(self,'handle'):
                self.handle.cancel_goal_async().add_done_callback(self._cancel_ack)
            return True

    def _cancel_ack(self,future):
        with self.lock:
            if self.active:
                self.active['state']='CANCEL_ACK'; self._save()

    def _result(self, uuid, future):
        with self.lock:
            if not self.active or self.active['uuid']!=uuid:return False
            try: status=future.result().status
            except Exception:
                self.reconcile=True; self._save(); return False
            if status not in (4,5,6): self.reconcile=True; self._save(); return False
            self.active=None; self._save(); return True

    def invalidate(self, generation=None):
        with self.lock:
            self.reconcile=True
            if generation is not None:self.generation=tuple(generation)
            self._save()

