#!/usr/bin/env python3
"""[Claude-06] NAV 모드 T4/T5/T6 격리 시험(노트북, 실차·LIMO 접속 없음). tools/run.sh로만 실행.
스택: 모의 limo_base(/odom·/imu·/scan, 정지) + 정적 TF + EKF 입력 관문 + ekf_node(ekf_light.yaml) + map_server + AMCL + light_safety(/cmd_vel_locked).
 TF  : /tf 3 s 동안 (부모,자식) 엣지와 발행 노드, 제거 시험(AMCL·EKF 각각 종료), 양성 대조(가짜 slam_toolbox가 map→odom 발행).
 MATCH: 같은 스택에서 AMCL에 (a)맞는 (b)1.5 m 어긋난 (c)다른 지도 초기 위치를 주고 worker와 같은 식으로 match ratio 계산.
 BEAMS: AMCL에 빔 수 242~245 가변 스캔 두 방식 + 고정 244."""
import ast, json, math, os, re, signal, subprocess, sys, time
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage
import tf2_ros

HERE = Path(__file__).resolve().parent
D28 = HERE.parents[1]; ROOT = D28.parents[1]
# match_sim.py는 main()을 import 시 실행하므로 필요한 함수만 소스에서 가져온다
_src = (HERE.parent / 'match' / 'match_sim.py').read_text().rsplit('\nmain()', 1)[0].replace('import json, math, re, sys', 'import json, math, re, sys')
_ns = {'__name__': 'match_sim'}; exec(compile(_src, 'match_sim', 'exec'), _ns)
load, raycast_map, ratio_fn, MAPS = _ns['load'], _ns['raycast'], _ns['ratio'], _ns['MAPS']
WORKER = D28 / 'web/bundle4/agent/limo_robot_agent/limo_robot_agent/localization_worker.py'
AMCL_KEYS = None
for n in ast.walk(ast.parse(WORKER.read_text())):
    if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'AMCL_KEYS':
        AMCL_KEYS = {k.arg: ast.literal_eval(k.value) for k in n.value.keywords}
NAV = '/opt/ros/humble/lib'
AMCL, MAPSRV, BRING = f'{NAV}/nav2_amcl/amcl', f'{NAV}/nav2_map_server/map_server', f'{NAV}/nav2_util/lifecycle_bringup'
EKF = ROOT / 'capstone_ws/install/robot_localization/lib/robot_localization/ekf_node'
LASER_X = 0.103
procs = {}
RUN = None


def spawn(name, cmd, env=None):
    log = open(RUN / f'{name}.log', 'a')
    procs[name] = subprocess.Popen([str(c) for c in cmd], stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    return procs[name]


def kill(name, sig=signal.SIGINT):
    p = procs.pop(name, None)
    if p and p.poll() is None:
        os.killpg(p.pid, sig)
        try: p.wait(6)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL); p.wait(3)


def cast(mp, lx, ly, yaw, ang_rel, rng, rmax=10.0):
    """match_sim.raycast 와 같은 방식, 임의의 상대 각도 배열. 반환: 거리(무한=반환 없음)"""
    step = mp['res']*0.5; ds = np.arange(0.1, rmax, step); a = yaw+ang_rel
    xs = lx+np.outer(np.cos(a), ds); ys = ly+np.outer(np.sin(a), ds); row, col = _ns['cell'](mp, xs, ys)
    inside = (row >= 0) & (row < mp['h']) & (col >= 0) & (col < mp['w']); hit = np.zeros(xs.shape, bool); hit[inside] = mp['occ'][row[inside], col[inside]]
    first = np.where(hit.any(1), hit.argmax(1), -1); r = np.where(first >= 0, ds[np.maximum(first, 0)], np.inf)
    return np.where(np.isfinite(r), r+rng.normal(0, 0.02, r.shape), r)


def qyaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class World:
    def __init__(self, node):
        self.n = node; self.map = None; self.pose = (0.0, 0.0, 0.0); self.mode = 'fixed244'; self.k = 0; self.rng = np.random.default_rng(5)
        self.po = node.create_publisher(Odometry, '/odom', 50); self.pi = node.create_publisher(Imu, '/imu', 20); self.ps = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.t0 = time.monotonic(); self.nodom = 0
        self.tfs = []; self.tfsub = node.create_subscription(TFMessage, '/tf', self.on_tf, 200)
        self.amcl = None; self.namcl = 0; self.cnt = {'/localization/odom_gated': 0, '/localization/imu_gated': 0}
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        node.create_subscription(Odometry, '/localization/odom_gated', lambda m: self.cnt.__setitem__('/localization/odom_gated', self.cnt['/localization/odom_gated']+1), 50)
        node.create_subscription(Imu, '/localization/imu_gated', lambda m: self.cnt.__setitem__('/localization/imu_gated', self.cnt['/localization/imu_gated']+1), 50)
        self.initp = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.nomo = node.create_client(Empty, '/request_nomotion_update')
        self.buf = tf2_ros.Buffer(); self.tl = tf2_ros.TransformListener(self.buf, node, spin_thread=False)
        self.last = {'odom': 0, 'imu': 0, 'scan': 0, 'nomo': 0}; self.nscan = 0; self.beams = []

    def on_amcl(self, m):
        self.amcl = (time.monotonic(), m); self.namcl += 1

    def on_tf(self, m):
        now = time.monotonic()
        for t in m.transforms: self.tfs.append((now, t.header.frame_id, t.child_frame_id))

    def tick(self):
        now = time.monotonic(); n = self.n
        stamp = n.get_clock().now().to_msg()
        if now - self.last['imu'] >= .01:
            self.last['imu'] = now; m = Imu(); m.header.stamp, m.header.frame_id = stamp, 'imu_link'; m.orientation.w = 1.0
            m.angular_velocity_covariance = [1e-6, 0., 0., 0., 1e-6, 0., 0., 0., 1e-6]; self.pi.publish(m)
        if now - self.last['odom'] >= .02:
            self.last['odom'] = now; o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_link'; o.pose.pose.orientation.w = 1.0
            self.po.publish(o)
        if now - self.last['scan'] >= .1 and self.map is not None:
            self.last['scan'] = now; x, y, th = self.pose; self.nscan += 1
            nb = 244 if self.mode == 'fixed244' else (242, 243, 244, 245)[self.nscan % 4]
            half = math.radians(110)
            m = LaserScan(); m.header.stamp, m.header.frame_id = stamp, 'laser_link'
            if self.mode == 'var_fov': inc = 2*half/(nb-1); ang0 = -half
            elif self.mode == 'var_trunc': inc = 2*half/243; ang0 = -half
            else: inc = 2*half/243; ang0 = -half
            lx, ly = x+LASER_X*math.cos(th), y+LASER_X*math.sin(th)
            ang = ang0+inc*np.arange(nb)
            r = cast(self.map, lx, ly, th, ang, self.rng); self.last_scan = (ang.copy(), r.copy())
            m.angle_min, m.angle_max, m.angle_increment = float(ang[0]), float(ang[-1]), float(inc); m.range_min, m.range_max, m.scan_time = .1, 10.0, .1
            m.ranges = [float(v) if np.isfinite(v) else float('inf') for v in r]; self.ps.publish(m); self.beams.append(nb)
        if self.nomo.service_is_ready() and now - self.last['nomo'] >= .5:
            self.last['nomo'] = now; self.nomo.call_async(Empty.Request())
        rclpy.spin_once(n, timeout_sec=.002)

    def run(self, s):
        end = time.monotonic()+s
        while time.monotonic() < end: self.tick()

    def send_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = self.n.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y); m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        c = [0.0]*36; c[0] = c[7] = .06; c[35] = .06; m.pose.covariance = c
        for _ in range(3): self.initp.publish(m); self.run(.2)

    def edges(self, since):
        d = {}
        for t, f, c in self.tfs:
            if t >= since: d[(f, c)] = d.get((f, c), 0)+1
        return d

    def tf_publishers(self):
        return sorted({(i.node_name) for i in self.n.get_publishers_info_by_topic('/tf')})

def wait_pose(w, s):
    t = time.monotonic(); w.amcl = None
    while time.monotonic()-t < s and w.amcl is None: w.tick()
    return w.amcl is not None


def start_loc(w, mapname, tag):
    d = MAPS[mapname]
    spawn(f'map_server_{tag}', [MAPSRV, '--ros-args', '-p', f'yaml_filename:={d/"map.yaml"}'])
    cfg = RUN / f'amcl_{tag}.yaml'
    lines = ['amcl:', '  ros__parameters:', '    use_sim_time: false'] + [f'    {k}: {str(v).lower() if isinstance(v, bool) else (repr(v) if isinstance(v, str) else v)}' for k, v in AMCL_KEYS.items()]
    cfg.write_text('\n'.join(lines).replace("'", '"')+'\n')
    spawn(f'amcl_{tag}', [AMCL, '--ros-args', '--params-file', cfg])
    w.run(1.5)
    p = subprocess.Popen([BRING, 'map_server', 'amcl'], stdout=open(RUN/f'bringup_{tag}.log', 'w'), stderr=subprocess.STDOUT)
    t = time.monotonic()
    while p.poll() is None and time.monotonic()-t < 40: w.tick()          # 센서 모의를 멈추지 않는다(안전 노드가 STALE로 래치하지 않게)
    if p.poll() is None: p.kill()
    return p.returncode


def stop_loc(tag):
    kill(f'amcl_{tag}'); kill(f'map_server_{tag}')


def main():
    global RUN
    assert os.environ.get('ROS_DOMAIN_ID') == '229', 'tools/run.sh로 실행'
    RUN = Path(sys.argv[1]).resolve(); RUN.mkdir(parents=True)
    rclpy.init(); node = rclpy.create_node('fake_limo_base'); w = World(node); res = {'started': time.strftime('%F %T')}
    maps = {k: load(v) for k, v in MAPS.items()}; w.map = maps['H']
    # H관 안 자유 칸의 한 자세(결정적): 시험용 참 자세
    rng = np.random.default_rng(7); P = _ns['sample_poses'](maps['H'], rng, 1)[0]; truth = (P[0], P[1], P[2]); w.pose = truth
    res['truth_pose_H'] = truth
    # --- 기반 스택
    spawn('static_fp_base', ['/opt/ros/humble/lib/tf2_ros/static_transform_publisher', '--z', '0.16', '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'])
    spawn('static_base_laser', ['/opt/ros/humble/lib/tf2_ros/static_transform_publisher', '--x', str(LASER_X), '--frame-id', 'base_link', '--child-frame-id', 'laser_link'])
    spawn('gate', [sys.executable, '-s', '-B', D28/'localization/ekf_gate/ekf_input_gate_node.py'])
    spawn('ekf', [EKF, '--ros-args', '-r', '__node:=ekf_filter_node', '--params-file', D28/'localization/config/ekf_light.yaml'])
    spawn('safety', [sys.executable, '-s', '-u', D28/'safety/light_safety_node.py', '--ros-args', '-p', 'output_topic:=/cmd_vel_locked', '-p', 'allow_motor_drive:=false',
                     '-p', "required:=['scan','odom']", '-p', 'stall_latch:=true', '-p', 'require_authority:=true', '-p', 'uncertain_latch:=true', '-p', 'stall_judge_latch:=true'])
    w.run(4.0)
    # ================= TF (T6) =================
    tf = {}
    rc = start_loc(w, 'H', 'a'); tf['bringup_rc'] = rc
    w.send_pose(*truth)
    tf['amcl_pose_received'] = wait_pose(w, 20)
    w.run(2.0)
    def window(name, s=3.0):
        t = time.monotonic(); n0 = len(w.tfs); w.run(s); e = w.edges(t)
        return {'edges': {f'{a}->{b}': c for (a, b), c in sorted(e.items())}, 'tf_publisher_nodes': w.tf_publishers(), 'tf_msgs': len(w.tfs)-n0}
    g0 = dict(w.cnt); tf['baseline'] = window('baseline'); tf['gate_msgs_during_baseline'] = {k: w.cnt[k]-g0[k] for k in g0}; tf['gate_alive'] = procs['gate'].poll() is None; tf['safety_alive'] = procs['safety'].poll() is None
    # 양성 대조: 같은 엣지를 내는 두 번째 발행자(가짜 slam_toolbox)
    ctrl = RUN/'fake_slam.py'
    ctrl.write_text("import rclpy,time\nfrom tf2_ros import TransformBroadcaster\nfrom geometry_msgs.msg import TransformStamped\nrclpy.init();n=rclpy.create_node('slam_toolbox');b=TransformBroadcaster(n)\ndef f():\n    t=TransformStamped();t.header.stamp=n.get_clock().now().to_msg();t.header.frame_id='map';t.child_frame_id='odom';t.transform.rotation.w=1.0;b.sendTransform(t)\nn.create_timer(.05,f);rclpy.spin(n)\n")
    spawn('fake_slam', [sys.executable, '-s', '-B', ctrl]); w.run(2.5)
    tf['control_duplicate_publisher'] = window('control')
    kill('fake_slam'); w.run(2.0)
    tf['after_control_removed'] = window('after_control')
    exp_nodes, exp_edges = ['amcl', 'ekf_filter_node'], {'map->odom', 'odom->base_footprint'}
    def judge(win):
        e = set(win['edges'])
        return {'publisher_nodes_ok': win['tf_publisher_nodes'] == exp_nodes, 'edge_set_ok': e == exp_edges, 'slam_toolbox_absent': 'slam_toolbox' not in win['tf_publisher_nodes']}
    tf['baseline_judge'] = judge(tf['baseline']); tf['control_judge'] = judge(tf['control_duplicate_publisher']); tf['after_control_judge'] = judge(tf['after_control_removed'])
    # 제거 시험(소유자 확인): AMCL 종료 → map→odom 사라지고 odom→base_footprint 유지
    kill('amcl_a'); w.run(1.0); tf['ablate_amcl'] = window('ablate_amcl')
    kill('ekf'); w.run(1.0); tf['ablate_amcl_and_ekf'] = window('ablate_both')
    res['T6_tf'] = tf
    stop_loc('a')
    # EKF 재기동(이후 시험 입력용)
    spawn('ekf2', [EKF, '--ros-args', '-r', '__node:=ekf_filter_node', '--params-file', D28/'localization/config/ekf_light.yaml']); w.run(3.0)
    # ================= MATCH (T4/T5) =================
    def match_case(tag, mapname, pose_sent, note):
        w.tfs.clear()
        rc = start_loc(w, mapname, tag); w.run(1.0); w.send_pose(*pose_sent)
        got = wait_pose(w, 15); w.run(10.0)
        # 최종 평가 5회
        vals = []
        for _ in range(5):
            w.run(.4)
            try:
                mo = w.buf.lookup_transform('map', 'odom', rclpy.time.Time()); ol = w.buf.lookup_transform('odom', 'laser_link', rclpy.time.Time())
            except Exception as e:
                vals.append(None); continue
            def xy(t): return t.transform.translation.x, t.transform.translation.y, qyaw(t.transform.rotation)
            (ax, ay, ath), (bx, by, bth) = xy(mo), xy(ol)
            px = ax+math.cos(ath)*bx-math.sin(ath)*by; py = ay+math.sin(ath)*bx+math.cos(ath)*by; yaw = ath+bth
            vals.append((px, py, yaw))
        a = w.amcl[1] if w.amcl else None
        out = {'note': note, 'bringup_rc': rc, 'amcl_pose_received': got, 'n_scans_so_far': w.nscan}
        if a:
            out['amcl_xy_yaw'] = (a.pose.pose.position.x, a.pose.pose.position.y, qyaw(a.pose.pose.orientation))
            out['amcl_cov'] = (a.pose.covariance[0], a.pose.covariance[7], a.pose.covariance[35])
            ex, ey = out['amcl_xy_yaw'][0]-truth[0], out['amcl_xy_yaw'][1]-truth[1]; out['amcl_err_m_vs_truth_in_H'] = math.hypot(ex, ey)
        # match ratio: worker와 같은 식, 지도 = 평가 대상 지도, 스캔 = 현재 지도 H에서 쏜 같은 스캔(마지막 보낸 스캔 재현)
        mp = maps[mapname]; ang, r = w.last_scan
        rs = []
        for v in vals:
            if v is None: rs.append(None); continue
            # v = map 좌표계의 laser 자세. raycast는 시계(월드=H지도 좌표)로 쏘므로 ang은 laser 기준각 + 로봇 yaw 보정이 필요 없다(ang은 laser_link 기준)
            rs.append(ratio_fn(mp, v[0], v[1], v[2], ang, r))
        out['laser_pose_in_map_samples'] = vals; out['match_ratio_samples'] = rs
        stop_loc(tag); w.run(1.0)
        return out
    m = {}
    w.mode = 'fixed244'
    m['a_correct_H'] = match_case('ma', 'H', truth, 'H지도 · 맞는 초기 위치')
    off = (truth[0]+1.5*math.cos(1.0), truth[1]+1.5*math.sin(1.0), truth[2])
    m['b_offset1p5_H'] = match_case('mb', 'H', off, 'H지도 · 1.5 m 어긋난 초기 위치')
    m['c_MCmap_sameposeframe'] = match_case('mc', 'MC', truth, '다른 지도(MC) 로드 · 같은 좌표 초기 위치')
    res['T4_T5_match'] = m
    # ================= BEAMS =================
    bm = {}
    for mode in ('fixed244', 'var_trunc', 'var_fov'):
        w.mode = mode; w.beams.clear(); w.nscan = 0
        start_loc(w, 'H', 'beam_'+mode); w.run(1.0); w.send_pose(*truth); got = wait_pose(w, 15); n0 = w.nscan; w.amcl = None; c0 = w.namcl; w.run(12.0)
        a = w.amcl[1] if w.amcl else None
        log = (RUN/f'amcl_beam_{mode}.log').read_text(errors='replace')
        bm[mode] = {'amcl_pose_received_after_init': got, 'amcl_pose_msgs_in_12s': w.namcl-c0, 'scans_sent': w.nscan, 'beam_counts_sent': sorted(set(w.beams)), 'amcl_err_m': None if not a else math.hypot(a.pose.pose.position.x-truth[0], a.pose.pose.position.y-truth[1]),
                    'amcl_cov_xy': None if not a else (a.pose.covariance[0], a.pose.covariance[7]), 'log_warn_error_lines': [l for l in log.splitlines() if re.search(r'WARN|ERROR|FATAL|rror', l)][:10], 'amcl_alive': procs.get('amcl_beam_'+mode) is not None and procs['amcl_beam_'+mode].poll() is None}
        stop_loc('beam_'+mode); w.run(1.0)
    res['beams'] = bm
    res['alive_at_end'] = {k: p.poll() is None for k, p in procs.items()}
    (RUN/'result.json').write_text(json.dumps(res, indent=1, default=str))
    print(json.dumps(res, default=str)[:3000], flush=True)


try:
    main()
finally:
    for k in list(procs): kill(k)
