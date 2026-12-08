"""Real RMF Dispatcher and Adapter with unmodified bundle5 and a synthetic HTTP Agent."""

import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from fixture import Fixture, ROBOT
from limo_rmf_adapter.coords import Transform
from rmf_client import RmfClient
from ws_sink import WsSink

ROOT=Path(__file__).resolve().parent
PREFIX=Path.home()/'rmf_isolated/prefix/opt/ros/humble/lib'


def wait(fn, secs, message):
    end=time.monotonic()+secs
    while time.monotonic()<end:
        result=fn()
        if result:
            return result
        time.sleep(.15)
    raise AssertionError(message)


def main(tmp):
    f=Fixture(tmp)
    f.load(f.rmf)
    processes=[]; logs=[]
    ws=WsSink(0)
    stop=threading.Event()
    errors=[]
    policy={'finish':'SUCCEEDED'}

    def spawn(name, args):
        out=(ROOT/'evidence'/f'core_{name}.txt').open('w')
        logs.append(out)
        processes.append(subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT))

    def simulate():
        current=None
        try:
            while not stop.wait(.15):
                for c in f.post():
                    if c['type']=='navigate_to_pose' and current is None:
                        current=c
                        f.ack(c,'EXECUTING')
                        f.active={'mission_id':c['mission_id'],'command_id':c['command_id'],'goal_handle_available':True}
                        started=time.monotonic()
                    if c['type']=='cancel_mission':
                        if current:
                            f.ack(current,'CANCELED')
                        f.ack(c,'SUCCEEDED')
                        current=f.active=None
                if current and policy['finish'] and time.monotonic()-started>1.5:
                    goal=current['payload']['goal']
                    if policy['finish']=='SUCCEEDED':
                        f.location=[goal['x'],goal['y'],goal['yaw_rad']]
                    f.ack(current,policy['finish'])
                    current=f.active=None
        except Exception as exc:
            errors.append(str(exc))

    t=threading.Thread(target=simulate,daemon=True)
    node=None
    try:
        t.start()
        spawn('schedule',[str(PREFIX/'rmf_traffic_ros2/rmf_traffic_schedule')])
        spawn('dispatcher',[str(PREFIX/'rmf_task_ros2/rmf_task_dispatcher')])
        cfg=json.loads((ROOT/'candidate/rmf_adapter/config/fleet.json').read_text())
        cfg.update(fleet_name='synthetic_fleet',robot_name=ROBOT,mission_robot_id=ROBOT,map_name='SyntheticL1')
        tf=Transform.from_config(cfg['transform_rmf_from_nav2'])
        loc={name:point for name,point in [('start',tuple(f.location[:2])),('goal',(0.,0.)),('other',(1.25,0.))]}
        cfg['waypoints']=[{'name':k,'rmf':tf.nav2_to_rmf(*v)[:2],'charger':k=='start'} for k,v in loc.items()]
        cfg['lanes']=[['start','goal'],['goal','other']]
        cfg['onboard_map']={k:f.maps[0][k] for k in ('map_version_id','bundle_sha256')}
        file=Path(tmp)/'synthetic-graph.json'
        file.write_text(json.dumps(cfg))
        spawn('adapter',[sys.executable,'-u','-m','limo_rmf_adapter.adapter_node',
                         '--config',str(file),'--server-url',f.url,'--token-file',str(f.rmf_token),
                         '--state-dir',str(Path(tmp)/'rmf_state'),
                         '--rmf-api-uri',f'ws://127.0.0.1:{ws.srv.getsockname()[1]}'])
        rclpy.init()
        node=RmfClient()
        robot=wait(lambda:node.robot(ROBOT),30,'no fleet state received')
        rx,ry,yaw=tf.nav2_to_rmf(*f.location)
        assert math.hypot(rx-robot.location.x,ry-robot.location.y)<.08
        assert abs(math.atan2(math.sin(yaw-robot.location.yaw),math.cos(yaw-robot.location.yaw)))<.08
        assert abs(robot.battery_percent-72)<.5
        assert robot.location.level_name=='SyntheticL1'
        print('PASS FleetState level, position, yaw and battery')

        task=node.dispatch_patrol(['goal'])
        tid=task['state']['booking']['id']
        assigned=wait(lambda: (lambda s:s if s and s.assignment.is_assigned else None)(node.dispatch_state(tid)),
                      24,'patrol task not assigned')
        assert assigned.assignment.fleet_name=='synthetic_fleet'
        print('PASS Dispatcher assigned waypoint to the onboard adapter')
        wait(lambda:ws.status(tid)=='completed',40,'completed task update not received')
        mission=f.rmf.list_missions(ROBOT)[0]
        assert mission['status']=='SUCCEEDED' and mission['created_by']=='rmf-demo'
        print('PASS initial task reached bundle5 Agent endpoint and completed')
        policy['finish']=False
        task=node.dispatch_patrol(['other'])
        tid=task['state']['booking']['id']
        active=wait(lambda:next((m for m in f.rmf.list_missions(ROBOT) if m['status']=='EXECUTING'),None),
                    28,'second task did not reach the Agent')
        result=node.cancel(tid)
        assert result and result.get('success'),result
        wait(lambda:f.rmf.get_mission(active['mission_id'])['status']=='CANCELED',22,'cancel not confirmed')
        wait(lambda:ws.status(tid)=='canceled',22,'cancel task update not received')
        assert not errors, errors
        print('PASS Dispatcher cancel reached bundle5 Agent endpoint and returned canceled')
        policy['finish']='FAILED'
        task=node.dispatch_patrol(['start'])
        fail_tid=task['state']['booking']['id']
        failed=wait(lambda:next((m for m in f.rmf.list_missions(ROBOT) if m['status']=='FAILED'),None),
                    28,'synthetic Agent failure did not reach bundle5')
        assert failed['created_by']=='rmf-demo'
        time.sleep(3.0)
        adapter_log=(ROOT/'evidence/core_adapter.txt').read_text()
        assert 'FAILED' in adapter_log
        status=ws.status(fail_tid)
        assert status != 'completed'
        print(f'PASS Agent/Manager/Adapter exposed failure; Dispatcher task status after 3 s: {status}')

    finally:
        for proc in reversed(processes):
            if proc.poll() is None: proc.terminate()
        for proc in reversed(processes):
            try: proc.wait(timeout=6)
            except subprocess.TimeoutExpired: proc.kill(); proc.wait(timeout=4)
        if node is not None:
            rclpy.shutdown()
        stop.set(); t.join(5)
        ws.close()
        f.close()
        for out in logs: out.close()


if __name__=='__main__':
    with tempfile.TemporaryDirectory(prefix='bundle5-rmf-') as tmp:
        main(tmp)
