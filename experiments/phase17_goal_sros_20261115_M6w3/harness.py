"""Isolated experiment only; real rclpy mock action, separate processes, test credentials."""
import json, os, socket, subprocess, sys, threading, time
from pathlib import Path
if os.environ.get('CAPSTONE_PRIVATE_ROS_TEST') != '1' or {n for _,n in socket.if_nameindex()} != {'lo'}:
    raise RuntimeError('private network required')
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'phase16_goal_arbiter_20261115_D2k8'))
import rclpy
from rclpy.action import ActionClient,ActionServer,CancelResponse,GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from arbiter import Arbiter

def wait(pred,timeout=8):
    until=time.monotonic()+timeout
    while time.monotonic()<until:
        if pred():return True
        time.sleep(.02)
    return False

def server():
    rclpy.init(args=['--ros-args','--enclave','/server'])
    node=Node('mock_server',enable_rosout=False,start_parameter_services=False)
    def goal(req):
        print('SERVER_REQUEST x='+str(req.pose.pose.position.x),flush=True)
        if req.pose.pose.position.x==3:time.sleep(1.5)
        return GoalResponse.ACCEPT
    def execute(h):
        print('SERVER_ACCEPTED '+bytes(h.goal_id.uuid).hex(),flush=True)
        if h.request.pose.pose.position.x==1:
            time.sleep(.3);h.succeed();print('SERVER_SUCCESS',flush=True);return NavigateToPose.Result()
        while not h.is_cancel_requested:
            h.publish_feedback(NavigateToPose.Feedback());time.sleep(.05)
        print('SERVER_CANCEL '+bytes(h.goal_id.uuid).hex(),flush=True)
        time.sleep(3);h.canceled();print('SERVER_TERMINAL_CANCELED',flush=True);return NavigateToPose.Result()
    action=ActionServer(node,NavigateToPose,'/test_nav',execute,goal_callback=goal,
        cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
    ex=MultiThreadedExecutor(num_threads=6);ex.add_node(node)
    print('SERVER_READY',flush=True)
    try:ex.spin()
    finally:ex.shutdown();action.destroy();node.destroy_node()

def agent(mode,journal):
    rclpy.init(args=['--ros-args','--enclave','/agent'])
    node=Node('agent_probe',enable_rosout=False,start_parameter_services=False)
    client=ActionClient(node,NavigateToPose,'/test_nav')
    ex=MultiThreadedExecutor(num_threads=4);ex.add_node(node)
    thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
    try:
        assert client.wait_for_server(timeout_sec=6)
        a=Arbiter(client,Path(journal),('gate-a',1,1,1))
        if mode.startswith('recover'):
            print('RESTORED active='+str(a.active is not None)+' reconciliation='+str(a.reconcile),flush=True)
            if mode=='recover_terminal':
                assert not a.reconcile and a.active is None
                assert a.submit('WEB','cmd',('gate-a',1,1,1))=='DUPLICATE'
                print('TERMINAL_DUPLICATE_NO_SEND',flush=True)
            else:
                assert a.reconcile and a.submit('WEB','new',('gate-a',1,1,1))=='BLOCKED'
                print('RESTORE_BLOCKED',flush=True)
            return
        if mode=='race':
            bar=threading.Barrier(4);out=[]
            def request(owner):bar.wait();out.append(a.submit(owner,owner,('gate-a',1,1,1),2))
            ts=[threading.Thread(target=request,args=(owner,)) for owner in ('WEB','RMF','EXPLORE')]
            for t in ts:t.start()
            bar.wait()
            for t in ts:t.join()
            assert sorted(out)==['BLOCKED','BLOCKED','RESERVED'],out
            assert wait(lambda:a.active and a.active['uuid'])
            own=a.active['owner'];ident=a.active['uuid'];assert a.stop(own)
            assert wait(lambda:a.active and a.active['state']=='CANCEL_ACK')
            assert a.submit('WEB','after',('gate-a',1,1,1))=='BLOCKED'
            print('RACE_RESERVED_ONE UUID='+ident+' CANCEL_ACK_BLOCKED',flush=True)
            assert wait(lambda:a.active is None,8)
            print('TERMINAL_CONFIRMED',flush=True);return
        if mode=='pre_send':
            # Test-only injection point: journal reservation is already persisted,
            # but no Action request is submitted before the process is killed.
            def stalled_send(*args,**kwargs):
                print('PRE_SEND_DURABLE',flush=True);time.sleep(30)
                raise RuntimeError('test injection unexpectedly resumed')
            client.send_goal_async=stalled_send
        x=3 if mode=='delayed' else (1 if mode=='terminal' else 2)
        assert a.submit('WEB','cmd',('gate-a',1,1,1),x)=='RESERVED'
        print('RESERVED',flush=True)
        if mode=='delayed':
            time.sleep(20);return
        assert wait(lambda:a.active is None or a.active.get('uuid'))
        if mode=='terminal':
            assert wait(lambda:a.active is None)
            print('TERMINAL',flush=True);time.sleep(20);return
        print('ACCEPTED UUID='+a.active['uuid'],flush=True)
        if mode=='cancel':
            assert a.stop('WEB');assert wait(lambda:a.active and a.active['state']=='CANCEL_ACK')
            print('CANCEL_ACK',flush=True)
        time.sleep(20)
    finally:
        ex.shutdown(timeout_sec=2);thread.join(timeout=2);client.destroy();node.destroy_node();rclpy.shutdown()

def orchestrate():
    processes=[]
    def start(name,mode,*args):
        log=open(HERE/(name+'.log'),'w',buffering=1)
        p=subprocess.Popen([sys.executable,__file__,mode,*map(str,args)],stdout=log,stderr=subprocess.STDOUT)
        processes.append((p,log));return p
    def contains(name,term):return term in (HERE/(name+'.log')).read_text(errors='replace')
    def kill(p):
        if p.poll() is None:p.kill()
        p.wait(timeout=5)
    def recover(name,journal,terminal=False):
        p=start(name,'recover_terminal' if terminal else 'recover',journal)
        assert p.wait(timeout=12)==0,(name,(HERE/(name+'.log')).read_text())
    try:
        s=start('server','server');assert wait(lambda:contains('server','SERVER_READY'))
        p=start('race','race',HERE/'race_journal.json');assert p.wait(timeout=15)==0
        for case,marker in [('delayed','RESERVED'),('accepted','ACCEPTED UUID='),('cancel','CANCEL_ACK'),('terminal','TERMINAL')]:
            j=HERE/(case+'_journal.json');p=start(case,case,j)
            assert wait(lambda:contains(case,marker),10),case
            if case=='delayed':
                # Ensure the mock server observed the request before killing during delayed acceptance.
                assert wait(lambda:contains('server','SERVER_REQUEST x=3.0'))
            kill(p);recover('restored_'+case,j,case=='terminal')
            print('PROCESS_CASE '+case+' PASS',flush=True)
        # Explicit counterexample: two independent processes, credentials and journals, no interprocess lock.
        before=(HERE/'server.log').read_text().count('SERVER_ACCEPTED')
        p=start('dual_a','accepted',HERE/'dual_a_journal.json')
        q=start('dual_b','accepted',HERE/'dual_b_journal.json')
        assert wait(lambda:contains('dual_a','ACCEPTED UUID=') and contains('dual_b','ACCEPTED UUID='),12)
        after=(HERE/'server.log').read_text().count('SERVER_ACCEPTED')
        assert after-before==2,(before,after)
        print('MULTIPROCESS_FENCING FAIL two_server_accepted_same_agent_credentials',flush=True)
        kill(p);kill(q)
        print('COMBINED_RACE PASS',flush=True)
    finally:
        for p,log in processes:
            if p.poll() is None:kill(p)
            log.close()

if __name__=='__main__':
    if len(sys.argv)==1:orchestrate()
    elif sys.argv[1]=='server':server()
    else:agent(sys.argv[1],sys.argv[2])
