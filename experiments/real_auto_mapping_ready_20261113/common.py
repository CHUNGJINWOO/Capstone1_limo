"""Session ownership and readiness helpers; no ROS publishers or motor control."""
import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def new_run(base):
    base = Path(base).expanduser()
    base.mkdir(parents=True, exist_ok=True)
    day = datetime.datetime.now().astimezone().strftime('%Y%m%d')
    for number in range(1, 10000):
        path = base / f'{day}_run_{number:03d}'
        try:
            path.mkdir(mode=0o700)
            (path / 'maps').mkdir()
            return path
        except FileExistsError:
            continue
    raise RuntimeError('No unused run number')


def proc_identity(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rpartition(') ')[2].split()
        return int(fields[19]), int(fields[3]), fields[0]  # start ticks, session, state
    except (OSError, ValueError, IndexError):
        return None


class Owned:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.processes = {}

    def start(self, name, command):
        if name in self.processes and self.processes[name][0].poll() is None:
            raise RuntimeError(f'{name} already running')
        with (self.directory / f'{name}.log').open('a') as log:
            # stdin=DEVNULL: children must not share the operator's terminal. `ros2 bag record`
            # switches the tty to raw mode and consumes keystrokes, which made the supervisor's
            # readline() see EOF and shut down on any key press (observed 2026-11-13).
            p = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True)
        identity = proc_identity(p.pid)
        if not identity:
            raise RuntimeError(f'{name} exited during startup')
        self.processes[name] = (p, identity[0])
        return p

    def members(self, name):
        if name not in self.processes:
            return {}
        p, born = self.processes[name]
        found = {}
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            ident = proc_identity(int(entry.name))
            if ident and ident[1] == p.pid and ident[0] >= born and ident[2] != 'Z':
                found[int(entry.name)] = ident[0]
        return found

    def stop(self, name, grace=10):
        if name not in self.processes:
            return
        p, born = self.processes[name]
        ident = proc_identity(p.pid)
        # Let ros2 launch forward the first SIGINT itself; avoid double delivery.
        if ident and ident[0] == born and p.poll() is None:
            p.send_signal(signal.SIGINT)
        end = time.monotonic() + grace
        while self.members(name) and time.monotonic() < end:
            p.poll()
            time.sleep(.1)
        for sig in (signal.SIGTERM, signal.SIGKILL):
            members = self.members(name)
            if not members:
                break
            for pid, start in members.items():
                current = proc_identity(pid)
                if current and current[0] == start:
                    try:
                        os.kill(pid, sig)
                    except ProcessLookupError:
                        pass
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass
            time.sleep(.2)
        p.poll()
        if self.members(name):
            raise RuntimeError(f'Owned processes remain: {name}')


def ready_reasons(snapshot, *, depth, simulation, drive):
    reasons = []
    needed = ['scan', 'odom', 'odom_nav2', 'imu', 'map', 'global_costmap',
              'local_costmap', 'gate', 'cmd_output']
    if not simulation:
        needed += ['scan_slam', 'limo_status']
    if depth:
        needed += ['depth_cloud', 'depth_status']
    for key in needed:
        if snapshot.get('age', {}).get(key, 999) > (4 if 'costmap' in key or key == 'map' else 1):
            reasons.append(f'{key}: missing/stale')
    if snapshot.get('gate', {}).get('state') != 'NORMAL':
        reasons.append('Gate not NORMAL')
    if depth and snapshot.get('depth_status', {}).get('state') != 'ready':
        reasons.append('Depth not ready')
    if not simulation and snapshot.get('scan_slam_beams') != 244:
        reasons.append('scan_slam must have 244 beams')
    if not simulation and snapshot.get('motion_mode') != 0:
        reasons.append('Hardware is not confirmed 4WD differential')
    if not all(snapshot.get('tf', {}).get(k) for k in ['map->odom', 'odom->base_footprint', 'base_footprint->laser_link']):
        reasons.append('TF chain unavailable')
    expected = [{'name': 'stall_detector_node', 'namespace': '/'}]
    if snapshot.get('output_publishers') != expected:
        reasons.append('Output must have exactly one existing Safety Gate endpoint')
    if not drive and not simulation and snapshot.get('cmd_vel_publishers'):
        reasons.append('LOCKED mode has a /cmd_vel publisher')
    if snapshot.get('nav2_active') is not True:
        reasons.append('Nav2 lifecycle not active')
    return reasons


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def map_prefix(directory):
    for number in range(1, 10000):
        prefix = Path(directory)/f'map_{number:03d}'
        if not any(prefix.parent.glob(prefix.name+'.*')):
            return prefix
    raise RuntimeError('No unused map number')


def runtime_fault(snapshot, *, depth, simulation, drive):
    state = snapshot.get('gate', {}).get('state', 'UNKNOWN')
    if state not in ('NORMAL', 'STALL_PENDING'):
        return 'safety_gate:'+state
    for topic in ['gate', 'scan', 'odom', 'odom_nav2'] + (['depth_cloud','depth_status'] if depth else []):
        if snapshot.get('age', {}).get(topic, 999) > 1:
            return topic+':missing/stale'
    if not all(snapshot.get('tf', {}).values()) or len(snapshot.get('tf', {})) < 3:
        return 'TF unavailable'
    if snapshot.get('output_publishers') != [{'name':'stall_detector_node','namespace':'/'}]:
        return 'unexpected command publisher endpoint'
    if not simulation and not drive and snapshot.get('cmd_vel_publishers'):
        return 'LOCKED mode has a /cmd_vel publisher'
    if not simulation and snapshot.get('robot_error_code', 1) != 0:
        return 'LIMO error_code'
    return None
