"""Read-only diagnostics around unchanged Claude Gate class."""
import importlib.util,json,os,time
from pathlib import Path
src=Path(__file__).resolve().parents[2]/'experiments/safety_chain_fix_20261113/candidate_gate_r8/nodes/stall_detector_node.py'
spec=importlib.util.spec_from_file_location('gate_candidate',src);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
original=m.StallDetectorNode._act_poll
last=[0]
def poll(self):
 original(self)
 if time.monotonic()-last[0]>1:
  last[0]=time.monotonic()
  record=dict(mono=time.monotonic(),kind='gate_observer',servers={a:dict(lifecycle=c['lifecycle'],events=c['events'],sample_count=len(c['samples']),state=c['state'],pending=c['state_pending'],ready=self.gs_cli[c['lifecycle']].service_is_ready() if c['lifecycle'] else None,gids=c['gids'][-2:]) for a,c in self.act.items()})
  with open(os.environ['GATE_DIAG_PATH'],'a') as f:f.write(json.dumps(record)+'\n')
m.StallDetectorNode._act_poll=poll
m.main()
