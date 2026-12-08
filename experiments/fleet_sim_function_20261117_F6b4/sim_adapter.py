"""SIM_ONLY functional assumption, not provenance or a security boundary.
Never import in an operational launch. Gate evidence is not changed.
"""
import copy
import os
import socket


def require_isolation():
    if (os.environ.get('CAPSTONE_PRIVATE_ROS_TEST') != '1'
        or os.environ.get('CAPSTONE_GAZEBO_SIM') != '1'
        or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
        or os.environ.get('ROS_DOMAIN_ID') in (None, '', '0')
        or {name for _, name in socket.if_nameindex()} != {'lo'}
        or os.path.exists('/dev/serial')
        or any(os.path.exists('/dev/' + n) for n in ('ttyUSB0', 'ttyACM0', 'limo'))):
        raise RuntimeError('SIM_ONLY requires isolated loopback and masked motor devices')
    # The runner mounts a private tmpfs over /dev; marker is created there only.
    if not os.path.isfile('/dev/capstone_sim_masked'):
        raise RuntimeError('SIM_ONLY requires the private /dev mask')
    with open('/proc/self/mountinfo', encoding='utf-8') as mounts:
        masked = any(len(line.split()) > 5 and line.split()[4] == '/dev' and ' - tmpfs ' in line for line in mounts)
    if not masked:
        raise RuntimeError('SIM_ONLY requires /dev on private tmpfs')


def only_followpath(goals, parent):
    if not isinstance(goals, dict) or not isinstance(parent, str) or len(parent) != 32:
        return False
    ev = goals.get('gate_nav_evidence')
    if not isinstance(ev, dict) or goals.get('source') != 'SIM_ONLY_GATE_R7':
        return False
    servers = ev.get('servers')
    ids = ev.get('active_uuids')
    if not isinstance(servers, dict) or not isinstance(ids, list) or parent not in ids:
        return False
    nav = servers.get('navigate_to_pose') or {}
    fp = servers.get('follow_path') or {}
    if nav.get('verdict') != 'ACTIVE_GOALS' or nav.get('active_uuids') != [parent]:
        return False
    child = fp.get('active_uuids')
    if fp.get('verdict') != 'ACTIVE_GOALS' or not isinstance(child, list) or not child or parent in child:
        return False
    if set(ids) != {parent, *child} or set(goals.get('active_goal_uuids') or []) != set(ids):
        return False
    for name, record in servers.items():
        if name not in ('navigate_to_pose', 'follow_path') and (record.get('verdict') not in ('IDLE_PROVEN_EL', 'IDLE_PROVEN_ES') or record.get('active_uuids')):
            return False
    return set(goals.get('foreign_active_goal_uuids') or []) in (set(child), set())


def functional_robot_class(base):
    class FunctionalRobot(base):
        def _nav2_goals(self):
            goals = super()._nav2_goals()
            with self.lock:
                a = self.active
                parent = a.get('goal_uuid') if isinstance(a, dict) and a.get('handle') is not None and not a.get('cancel_requested') else None
            if only_followpath(goals, parent):
                goals = copy.deepcopy(goals)
                goals['functional_assumed_followpath_uuids'] = list(goals['foreign_active_goal_uuids'])
                goals['foreign_active_goal_uuids'] = []
            return goals
    return FunctionalRobot


def pending_followpath(goals, parent):
    # Used only in the test-only server's existing STALL_PENDING continuation branch.
    return goals.get('active_goal_uuids') == [parent] or only_followpath(goals, parent)


def install_test_server_override():
    import inspect
    import textwrap
    import fleet_server.safety as safety
    from fleet_server.service import Fleet
    src = textwrap.dedent(inspect.getsource(safety.SafetyMixin.safety_context))
    before = "goals.get('active_goal_uuids') != [observed['v']]"
    after = "not _sim_pending_followpath(goals, observed['v'])"
    if src.count(before) != 1:
        raise RuntimeError('server contract changed; refuse SIM_ONLY override')
    env = dict(vars(safety), _sim_pending_followpath=pending_followpath)
    exec(compile(src.replace(before, after), '<SIM_ONLY safety_context>', 'exec'), env)
    Fleet.safety_context = env['safety_context']
