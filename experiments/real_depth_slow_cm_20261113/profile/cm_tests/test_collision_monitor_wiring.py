"""Static wiring checks for the Collision Monitor variant (nothing is started). Source /opt/ros/humble, the capstone underlay and this bundle's overlay.
Compares against the footprint-only bundle ../real_depth_slow_fp_20261113."""
import importlib.util, sys, yaml
from pathlib import Path
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from launch_ros.actions import Node, SetRemap
from launch_ros.utilities import evaluate_parameters

root = Path(__file__).resolve().parents[1]
def load(path):
    spec = importlib.util.spec_from_file_location('l' + str(abs(hash(str(path)))), path); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m.generate_launch_description().entities
def val(c, x): return perform_substitutions(c, normalize_to_list_of_substitutions(x))
def ctx(ents, **kw):
    c = LaunchContext()
    for e in ents:
        if isinstance(e, DeclareLaunchArgument): c.launch_configurations[e.name] = val(c, e.default_value)
    c.launch_configurations.update(kw); return c
res = []
def check(n, ok, d=''): res.append(bool(ok)); print(('PASS ' if ok else 'FAIL ') + n + (f'  {d}' if d else ''))
new = load(root / 'reference/real_mapping_20261112.launch.py'); old = load(root.parent / 'real_depth_slow_fp_20261113/reference/real_mapping_20261112.launch.py')
for depth in ('true', 'false'):
    c = ctx(new, use_depth_camera=depth, scan_normalizer='true', use_sim_time='false'); co = ctx(old, use_depth_camera=depth, scan_normalizer='true', use_sim_time='false'); tag = f'depth={depth}: '
    grp = [e for e in new if isinstance(e, GroupAction)][0]
    pairs = [(val(c, a._SetRemap__src), val(c, a._SetRemap__dst)) for a in grp._GroupAction__actions if isinstance(a, SetRemap)]
    cm_in = [p for p in pairs if p[0] in ('cmd_vel_smoothed', 'behavior_server:cmd_vel')]
    check(tag + 'Nav2 outputs (smoother + behavior server) go ONLY to /cmd_vel_pre_cm', len(cm_in) == 2 and all(d == '/cmd_vel_pre_cm' for _, d in cm_in), str(cm_in))
    check(tag + 'no SetRemap sends anything to /cmd_vel or /cmd_vel_raw', not any(d in ('/cmd_vel', '/cmd_vel_raw', 'cmd_vel') for _, d in pairs))
    nodes = []
    for o in [e for e in new if isinstance(e, OpaqueFunction)]:
        f = getattr(o, 'function', None) or o._OpaqueFunction__function; nodes += [n for n in f(c) if isinstance(n, Node)]
    cm = [n for n in nodes if val(c, n.node_executable) == 'collision_monitor']
    check(tag + 'exactly one collision_monitor and one lifecycle manager for it', len(cm) == 1 and sum(val(c, n.node_executable) == 'lifecycle_manager' for n in nodes) == 1)
    p = evaluate_parameters(c, cm[0]._Node__parameters)[0]
    check(tag + 'monitor input /cmd_vel_pre_cm, output /cmd_vel_raw (the Gate input)', p['cmd_vel_in_topic'] == '/cmd_vel_pre_cm' and p['cmd_vel_out_topic'] == '/cmd_vel_raw')
    exp = ['scan', 'depth'] if depth == 'true' else ['scan']
    check(tag + f'observation sources {exp}', list(p['observation_sources']) == exp)
    check(tag + 'scan source /scan_slam, depth source /depth_obstacles/points', p['scan.topic'] == '/scan_slam' and p['depth.topic'] == '/depth_obstacles/points')
    def gate(ents, cc):
        g = [e for e in ents if isinstance(e, Node) and val(cc, e.node_executable) == 'stall_detector_node']
        return len(g) == 1, evaluate_parameters(cc, g[0]._Node__parameters)[0], [(val(cc, a), val(cc, b)) for a, b in g[0]._Node__remappings]
    gn, go = gate(new, c), gate(old, co)
    check(tag + 'exactly one Gate; parameters and remappings identical to the previous bundle', gn[0] and go[0] and gn[1] == go[1] and gn[2] == go[2] == [('/cmd_vel', '/cmd_vel_locked')])
    text = (root / 'reference/real_mapping_20261112.launch.py').read_text()
    check(tag + "launch never remaps any other node to '/cmd_vel_raw' or '/cmd_vel'", text.count("'/cmd_vel_raw'") == 0 and text.count("dst='/cmd_vel'") == 0)
y = yaml.safe_load(open(root / 'src/limo_capstone/config/collision_monitor_limo.yaml'))['collision_monitor']['ros__parameters']
pts = y['FootprintApproach']['points']; xs, ys = pts[0::2], pts[1::2]
check('monitor footprint covers the body mesh (x -0.163..0.161, y +-0.11) with padding >= 0.02', max(xs) >= 0.181 and min(xs) <= -0.183 and max(ys) >= 0.13 and min(ys) <= -0.13)
nav = (root / 'src/limo_capstone/config/integrated_nav2_depth_slow_params.yaml').read_text()
check('costmap robot_radius 0.22 / inflation 0.40 untouched', nav.count('robot_radius: 0.22') == 2 and nav.count('inflation_radius: 0.40') == 2)
check('source_timeout covers Depth latency + period (>= 1.0 s)', y['source_timeout'] >= 1.0, str(y['source_timeout']))
print(f'{sum(res)}/{len(res)} PASS (static only)'); sys.exit(0 if all(res) else 1)
