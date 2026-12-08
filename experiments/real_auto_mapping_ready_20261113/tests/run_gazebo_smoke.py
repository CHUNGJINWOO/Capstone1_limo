#!/usr/bin/env python3
"""Bounded simulation-only lifecycle check. Never imports the hardware launch."""
import json
import os
from pathlib import Path
import sys
import threading
import time
import signal

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory
from session import Session, arguments, graph_conflicts

reference = Path(os.environ['CAPSTONE_SIM_REFERENCE_WS']).resolve()
share = Path(get_package_share_directory('limo_capstone')).resolve()
assert share.is_relative_to(reference), 'Source only the existing simulation workspace for this test'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
assert int(os.environ['ROS_DOMAIN_ID']) >= 170, 'Use a fresh simulation-only domain >=170'
os.environ['IGN_PARTITION'] = f'real_ready_smoke_{os.getpid()}'
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
args = arguments(['--output',os.environ.get('READY_SIM_RESULTS','/tmp/limo-real-ready-gazebo'),
                  '--max-seconds','120'])
s = Session(args, simulation=True);s.share = str(share)
os.environ['ROS_LOG_DIR'] = str(s.directory/'ros_logs')
checks = []
def check(name, value):
    checks.append((name,bool(value)));print(('PASS ' if value else 'FAIL ')+name,flush=True)
def watchdog():
    print('FAIL watchdog: stopping only this simulation process group',flush=True)
    for name in ['frontier','bag','stack']:
        s.owned.stop(name,grace=2)
    os._exit(3)
timer=threading.Timer(300,watchdog);timer.start()
try:
    s.pump(2)
    assert not any(graph_conflicts(s.monitor).values()), 'Occupied test graph; refusing duplicates'
    launch = reference/'src/limo_capstone/launch/limo_integrated_auto_mapping_sim_diff.launch.py'
    s.owned.start('stack',['ros2','launch',str(launch),'start_explore:=false'])
    s.await_ready()
    check('actual Gazebo sensors/SLAM/Nav2/TF/Gate ready',not s.ready())
    s.start_bag()
    initial = s.monitor.snapshot()
    check('readiness did not start Frontier',not s.monitor.goals)
    s.start_frontier()
    def moved():
        now=s.monitor.snapshot(); a=initial.get('native_gt',{});b=now.get('native_gt',{})
        return ('x' in a and 'x' in b and ((a['x']-b['x'])**2+(a['y']-b['y'])**2)**.5>.20
                and bool(s.monitor.active_goals()))
    end=time.monotonic()+90
    movement=False
    while time.monotonic()<end and s.frontier_since is not None:
        s.tick()
        if moved():movement=True;break
    check('Frontier caused native Gazebo displacement >0.20m with an active Nav2 goal',movement)
    # SLAM publishes at a lower cadence than velocity/GT. Observe a real update,
    # rather than asserting that a map update coincides with the first 20 cm.
    until=time.monotonic()+20
    while time.monotonic()<until and s.frontier_since is not None:
        s.tick()
        if s.monitor.snapshot().get('map',{}).get('known',0)>initial.get('map',{}).get('known',0):break
    state=s.monitor.snapshot()
    check('SLAM known cells grew',state.get('map',{}).get('known',0)>initial.get('map',{}).get('known',0))
    paused=s.pause('Gazebo smoke explicit cancel')
    check('cancel response + actual terminal goals + stationary output/odometry confirmed',paused)
    check('at least one native goal actually CANCELED',any(v==5 for record in s.cancel_checks for v in record['terminal_status'].values()))
    if paused:
        result=s.save_map()
        check('PGM/YAML map saved',result['raster'])
        check('SLAM posegraph/data saved',result['posegraph'])
    if os.environ.get('READY_SIM_DROPOUT') == '1' and paused:
        s.start_frontier()  # Another explicit operator-equivalent start in simulation only.
        check('new Frontier goal after manual restart',bool(s.wait(lambda: s.monitor.active_goals(),10)))
        candidates=[]
        for pid in s.owned.members('stack'):
            try:
                argv=Path(f'/proc/{pid}/cmdline').read_bytes().decode().split('\0')
                if any(Path(a).name=='depth_obstacle_filter_node' for a in argv):candidates.append(pid)
            except OSError:pass
        check('fault injection identifies one owned depth-filter process',len(candidates)==1)
        if len(candidates)==1:
            os.kill(candidates[0],signal.SIGTERM)
            until=time.monotonic()+12
            while time.monotonic()<until and s.frontier_since is not None:s.tick()
            check('actual depth-filter loss pauses Frontier without reset',s.frontier_since is None and bool(s.fault))
            count=len(s.monitor.goals)
            until=time.monotonic()+3
            while time.monotonic()<until:s.tick()
            check('no automatic new goal after safety pause',len(s.monitor.goals)==count and not s.monitor.active_goals())
            check('no Gate reset called',s.monitor.snapshot().get('gate',{}).get('operator_unlatch_count')==0)
    check('graceful lifecycle shutdown confirmed',s.shutdown())
    check('owned process sessions have no leftovers',not any(s.owned.members(n) for n in s.owned.processes))
except Exception as exc:
    check('runtime exception: '+str(exc),False)
    # Simulation teardown only, never a real stack. Preserve raw failure evidence.
    for name in ['frontier','bag','stack']:
        s.owned.stop(name,grace=5)
    if not s.closed:s.finish_report()
finally:
    timer.cancel()
    (s.directory/'smoke_checks.json').write_text(json.dumps(checks,indent=2)+'\n')
    if rclpy.ok():rclpy.shutdown()
print(f'{sum(ok for _,ok in checks)}/{len(checks)} PASS; private results: {s.directory}',flush=True)
sys.exit(0 if checks and all(ok for _,ok in checks) else 1)
