"""Private ROS mock only; cooperative local fencing, synthetic attestation."""
import os,socket,subprocess,sys,threading,time
from pathlib import Path
if os.environ.get('CAPSTONE_PRIVATE_ROS_TEST')!='1' or {n for _,n in socket.if_nameindex()}!={'lo'}:raise RuntimeError('private network required')
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from fence import Fence
HERE=Path(__file__).resolve().parent

def wait(pred,t=8):
 end=time.monotonic()+t
 while time.monotonic()<end:
  if pred():return True
  time.sleep(.02)
 return False

def worker(mode,path):
 try:f=Fence(path)
 except RuntimeError as e:
  if str(e)=='LOCKED':print('OWNERSHIP_DENIED',flush=True);return
  raise
 e=f.epoch;gen=('gate-a',1,2,3,4);att={'synthetic':True,'expires':time.monotonic()+60,'generation':list(gen)}
 print('OWNER epoch='+str(e)+' state='+repr(f.state()),flush=True)
 try:
  if mode=='recover':
   assert f.admit(e,att,gen)=='RECONCILIATION_REQUIRED'
   assert f.admit(e-1,att,gen)=='NOT_OWNER'
   assert not f.accept(e-1,'late') and not f.terminal(e-1,'late')
   print('RECOVERY_BLOCKED OLD_EPOCH_CALLBACK_REJECTED',flush=True);return
  assert f.admit(e,None,gen)=='NO_ATTESTATION'
  assert f.admit(e,dict(att,expires=time.monotonic()-1),gen)=='EXPIRED'
  for i in range(len(gen)):
   bad=list(gen);bad[i]='mismatch';assert f.admit(e,dict(att,generation=bad),gen)=='GENERATION_MISMATCH'
  rclpy.init(args=['--ros-args','--enclave','/agent'])
  node=Node('agent_probe',enable_rosout=False,start_parameter_services=False)
  client=ActionClient(node,NavigateToPose,'/test_nav');ex=MultiThreadedExecutor(num_threads=4);ex.add_node(node)
  thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
  try:
   assert client.wait_for_server(timeout_sec=7)
   assert f.reserve(e,att,gen)=='OK'
   # The cooperative fence is checked immediately before the real ROS send.
   assert f.owns(e)
   goal=NavigateToPose.Goal();goal.pose.pose.position.x=3.0 if mode=='late' else (1.0 if mode=='clean' else 2.0)
   future=client.send_goal_async(goal);print('SENT epoch='+str(e),flush=True)
   assert wait(future.done,8);handle=future.result();assert handle.accepted
   uid=bytes(handle.goal_id.uuid).hex();assert f.accept(e,uid)
   print('ACCEPTED uuid='+uid,flush=True)
   result=handle.get_result_async()
   if mode=='cancel':
    cancel=handle.cancel_goal_async();assert wait(cancel.done)
    assert any(bytes(g.goal_id.uuid).hex()==uid for g in cancel.result().goals_canceling)
    assert f.admit(e,att,gen)=='RECONCILIATION_REQUIRED' and not result.done()
    print('CANCEL_ACK_BLOCKED',flush=True)
   if mode in ('clean','cancel'):
    assert wait(result.done,8);assert result.result().status==(5 if mode=='cancel' else 4);assert f.terminal(e,uid)
    print('TERMINAL_OBSERVED state='+str(result.result().status),flush=True);return
   time.sleep(30)
  finally:
   ex.shutdown(timeout_sec=3);thread.join(timeout=3);client.destroy();node.destroy_node();rclpy.shutdown()
 finally:f.close()

def main():
 procs=[]
 def start(name,args):
  fd=open(HERE/(name+'.log'),'w',buffering=1);p=subprocess.Popen([sys.executable,*args],stdout=fd,stderr=subprocess.STDOUT);procs.append((p,fd));return p
 def text(name):return (HERE/(name+'.log')).read_text(errors='replace')
 def kill(p):
  if p.poll() is None:p.kill()
  p.wait(timeout=5)
 try:
  server_script=HERE.parent/'phase17_goal_sros_20261115_M6w3'/'harness.py'
  server=start('server',[server_script,'server']);assert wait(lambda:'SERVER_READY' in text('server'))
  db=HERE/'shared.db';a=start('race_a',[__file__,'owner',db]);b=start('race_b',[__file__,'owner',db])
  assert wait(lambda:('OWNERSHIP_DENIED' in text('race_a') or 'OWNERSHIP_DENIED' in text('race_b')) and ('ACCEPTED uuid=' in text('race_a') or 'ACCEPTED uuid=' in text('race_b')),15)
  winner=a if 'ACCEPTED uuid=' in text('race_a') else b
  assert text('server').count('SERVER_ACCEPTED')==1
  kill(winner);r=start('recovery',[__file__,'recover',db]);assert r.wait(timeout=10)==0
  assert 'RECOVERY_BLOCKED OLD_EPOCH_CALLBACK_REJECTED' in text('recovery')
  print('COOPERATIVE_SINGLE_HOST_RACE PASS server_goals=1 recovery_blocked',flush=True)
  # Separate shared store; simulate killing an owner while server delays acceptance.
  late=HERE/'late.db';p=start('late',[__file__,'late',late])
  assert wait(lambda:'SERVER_REQUEST x=3.0' in text('server'),10);kill(p)
  r=start('late_recovery',[__file__,'recover',late]);assert r.wait(timeout=10)==0
  assert 'RECOVERY_BLOCKED' in text('late_recovery')
  assert wait(lambda:'SERVER_ACCEPTED' in text('server') and text('server').count('SERVER_ACCEPTED')>=2,6)
  print('LATE_ACCEPT_AFTER_DEATH PASS recovery_remains_blocked',flush=True)
  # A separate store with genuine mock terminal permits next generation.
  clean=HERE/'clean.db';p=start('clean1',[__file__,'clean',clean]);assert p.wait(timeout=15)==0
  q=start('clean2',[__file__,'clean',clean]);assert q.wait(timeout=15)==0
  print('NEW_GENERATION_AFTER_OBSERVED_TERMINAL PASS',flush=True)
  p=start('cancel',[__file__,'cancel',HERE/'cancel.db']);assert p.wait(timeout=15)==0
  print('CANCEL_ACK_NOT_TERMINAL PASS',flush=True)
 finally:
  for p,fd in procs:
   if p.poll() is None:kill(p)
   fd.close()

if __name__=='__main__':
 if len(sys.argv)==1:main()
 else:worker(sys.argv[1],sys.argv[2])
