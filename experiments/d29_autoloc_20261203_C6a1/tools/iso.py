#!/usr/bin/env python3
"""[Claude-06 12-03] 격리 ROS 시험(노트북, LIMO 접속 없음). run_iso.sh로만 실행.
global  : 12/3 실스캔(정지) + 그 세션 지도 → AMCL /reinitialize_global_localization + nomotion 갱신. 현 입자 수와 늘린 입자 수.
seed    : 같은 표본에서 autoloc_node(/initialpose) → AMCL → worker 확정 기준(정합률≥0.60, cov≤0.25/0.30) 평가. 틀린 UNIQUE를 넣으면 확정 기준이 거르는지도.
corridor: 합성 긴 복도 주행(오도메트리 오차 0) → AMCL cov_xx가 거리에 따라 느는지, alpha3·특징물 효과."""
import ast, json, math, os, signal, subprocess, sys, time
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data, QoSProfile, QoSDurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
import tf2_ros

HERE = Path(__file__).resolve().parent; D29 = HERE.parent; ROOT = D29.parents[1]
sys.path.insert(0, str(HERE))
from autoloc import Localizer, wrap
import test_autoloc as T
WORKER = ROOT / 'experiments/d28_light_onboard_20261202_L1a0/web/bundle5/agent/limo_robot_agent/limo_robot_agent/localization_worker.py'
AMCL_KEYS = next({k.arg: ast.literal_eval(k.value) for k in n.value.keywords} for n in ast.walk(ast.parse(WORKER.read_text())) if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'AMCL_KEYS')
LIB = '/opt/ros/humble/lib'; LX = 0.103
procs = {}; RUN = None


def spawn(name, cmd):
    procs[name] = subprocess.Popen([str(c) for c in cmd], stdout=open(RUN / f'{name}.log', 'a'), stderr=subprocess.STDOUT, start_new_session=True)
    return procs[name]


def kill(name):
    p = procs.pop(name, None)
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try: p.wait(6)
        except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL); p.wait(3)


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class World:
    def __init__(self, n):
        self.n = n; self.odom = [0.0, 0.0, 0.0]; self.v = 0.0; self.scan = None; self.occ_true = None; self.true = None
        self.tf = tf2_ros.TransformBroadcaster(n); self.st = tf2_ros.StaticTransformBroadcaster(n)
        t = TransformStamped(); t.header.frame_id, t.child_frame_id = 'base_footprint', 'laser_link'; t.transform.translation.x = LX; t.transform.rotation.w = 1.0; self.st.sendTransform(t)
        self.od = n.create_publisher(Odometry, '/odometry/filtered', 20); self.sc = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.initp = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.amcl = None; self.namcl = 0; self.result = None
        n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        n.create_subscription(String, '/autoloc/result', lambda m: setattr(self, 'result', json.loads(m.data)), QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.cl = {s: n.create_client(Empty, '/' + s) for s in ('request_nomotion_update', 'reinitialize_global_localization')}
        self.start = n.create_client(Trigger, '/autoloc/start')
        self.t_tf = self.t_sc = self.t_prev = 0.0

    def on_amcl(self, m): self.amcl = m; self.namcl += 1

    def tick(self):
        now = time.monotonic()
        if now - self.t_tf >= 1 / 30:
            dt = 0.0 if not self.t_prev else now - self.t_prev; self.t_prev = self.t_tf = now
            if self.v:
                for p in (self.odom, self.true):
                    p[0] += self.v * dt * math.cos(p[2]); p[1] += self.v * dt * math.sin(p[2])
            stamp = self.n.get_clock().now().to_msg()
            t = TransformStamped(); t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_footprint'
            t.transform.translation.x, t.transform.translation.y = self.odom[0], self.odom[1]; t.transform.rotation.z, t.transform.rotation.w = math.sin(self.odom[2] / 2), math.cos(self.odom[2] / 2)
            self.tf.sendTransform(t)
            o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'; o.twist.twist.linear.x = self.v; o.pose.pose.orientation.w = 1.0; self.od.publish(o)
        if now - self.t_sc >= .1 and (self.scan is not None or self.occ_true is not None):
            self.t_sc = now
            if self.occ_true is not None:
                x, y, th = self.true
                r = T.scan(self.occ_true, x + LX * math.cos(th), y + LX * math.sin(th), th, 0.01, int(now * 1000) % 100000)
                ang0, inc = T.BEAMS[0], T.BEAMS[1] - T.BEAMS[0]; rmax = 12.0
            else:
                r, ang0, inc, rmax = self.scan
            m = LaserScan(); m.header.stamp, m.header.frame_id = self.n.get_clock().now().to_msg(), 'laser_link'
            m.angle_min, m.angle_increment = float(ang0), float(inc); m.angle_max = float(ang0 + inc * (len(r) - 1)); m.range_min, m.range_max = 0.05, float(rmax); m.ranges = [float(v) for v in r]; self.sc.publish(m)
        rclpy.spin_once(self.n, timeout_sec=.003)

    def run(self, s):
        e = time.monotonic() + s
        while time.monotonic() < e: self.tick()

    def wait(self, fn, s):
        e = time.monotonic() + s
        while time.monotonic() < e:
            self.tick()
            if fn(): return True
        return False

    def call(self, name):
        if self.wait(self.cl[name].service_is_ready, 10):
            f = self.cl[name].call_async(Empty.Request()); return self.wait(f.done, 5)
        return False

    def init_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = self.n.get_clock().now().to_msg(); m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2); c = [0.0] * 36; c[0] = c[7] = .06; c[35] = .06; m.pose.covariance = c
        self.wait(lambda: self.initp.get_subscription_count() >= 1, 8)
        for _ in range(3): self.initp.publish(m); self.run(.2)


def write_map(grid, res, origin, name):
    h, w = grid.shape; px = np.full((h, w), 205, np.uint8); px[(grid >= 0) & (grid < 25)] = 254; px[grid >= 65] = 0
    (RUN / f'{name}.pgm').write_bytes(b'P5\n%d %d\n255\n' % (w, h) + np.flipud(px).tobytes())
    (RUN / f'{name}.yaml').write_text(f'image: {name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{origin[0]}, {origin[1]}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return RUN / f'{name}.yaml'


def bring(w, nodes):
    p = subprocess.Popen([f'{LIB}/nav2_util/lifecycle_bringup', *nodes], stdout=open(RUN / 'bringup.log', 'a'), stderr=subprocess.STDOUT)
    w.wait(lambda: p.poll() is not None, 40); return p.poll()


def map_server(w, yaml):
    kill('map_server'); spawn('map_server', [f'{LIB}/nav2_map_server/map_server', '--ros-args', '-p', f'yaml_filename:={yaml}']); w.run(1.0); return bring(w, ['map_server'])


def amcl(w, **over):
    kill('amcl'); w.run(.5); k = dict(AMCL_KEYS, **over); cfg = RUN / 'amcl.yaml'
    cfg.write_text('\n'.join(['amcl:', '  ros__parameters:', '    use_sim_time: false'] + [f'    {a}: {str(b).lower() if isinstance(b, bool) else (repr(b) if isinstance(b, str) else b)}' for a, b in k.items()]).replace("'", '"') + '\n')
    spawn('amcl', [f'{LIB}/nav2_amcl/amcl', '--ros-args', '--params-file', cfg]); w.run(1.0); w.amcl = None; w.namcl = 0; return bring(w, ['amcl'])


def judge(w, L, scan, ref=None):
    """worker 확정 기준과 같은 식으로 현재 AMCL 자세 평가."""
    if w.amcl is None: return dict(amcl=False, worker_confirm=False)
    p = w.amcl.pose.pose; c = w.amcl.pose.covariance; x, y, th = p.position.x, p.position.y, yaw_of(p.orientation)
    r, a0, inc, rmax = scan; r = np.asarray(r); a = a0 + inc * np.arange(r.size); ok = np.isfinite(r) & (r > .05) & (r < rmax * .98)
    ratio = L.ratio(x + LX * math.cos(th), y + LX * math.sin(th), th, r[ok], a[ok])
    o = dict(amcl=True, x=x, y=y, yaw=th, cov=(c[0], c[7], c[35]), ratio=ratio, cov_ok=bool(c[0] <= .25 and c[7] <= .25 and c[35] <= .30))
    o['worker_confirm'] = bool(o['cov_ok'] and ratio >= .60)
    if ref is not None:
        o['err_m'] = math.hypot(x - ref[0], y - ref[1]); o['err_deg'] = abs(math.degrees(wrap(th - ref[2])))
        o['correct'] = bool(o['err_m'] < .5 and o['err_deg'] < 15)
    return o


def samples(name, n):
    z = np.load(D29 / 'data' / f'{name}.npz'); L = Localizer.from_occupancy(z['grid'], float(z['res']), z['origin'])
    out = []
    for i in range(len(z['ranges'])):
        nb, a0, inc, rmin, rmax = z['meta'][i]; r = z['ranges'][i][:int(nb)]; ref = z['ref'][i]
        if ref[6] > .30 or ref[7] > .05: continue   # r2: 저속 직진 스캔도 허용(스캔 1회 왜곡 몇 cm), r1은 정지(.005/.01)만
        a = a0 + inc * np.arange(int(nb)); ok = np.isfinite(r) & (r > .05) & (r < 12)
        if L.ratio(ref[0], ref[1], ref[2], r[ok], a[ok]) < .8: continue
        if any(math.hypot(ref[3] - s['ref'][0], ref[4] - s['ref'][1]) < 0.4 and abs(wrap(ref[5] - s['ref'][2])) < 0.6 for s in out): continue
        out.append(dict(i=i, scan=(r.astype(float), a0, inc, rmax), ref=(ref[3], ref[4], ref[5])))
    k = np.linspace(0, len(out) - 1, min(n, len(out))).astype(int)
    return z, L, [out[j] for j in sorted(set(k))]


def part_global(w, res):
    for name in ('mc1', 'mc2d', 'mc2b'):
        z, L, S = samples(name, 5); map_server(w, write_map(z['grid'], float(z['res']), z['origin'], name))
        for s in S:
            for label, over in (('p2000', {}), ('p20000', dict(max_particles=20000, min_particles=5000))):
                w.scan = s['scan']; w.odom = [0.0, 0.0, 0.0]; w.run(.5); rc = amcl(w, **over)
                ok = w.call('reinitialize_global_localization'); w.amcl = None
                hist = []
                for k in range(60):
                    w.call('request_nomotion_update'); w.run(.15)
                    if k in (9, 29, 59): hist.append(judge(w, L, s['scan'], s['ref']))
                row = dict(map=name, sample=s['i'], variant=label, rc=rc, reinit=ok, after10=hist[0], after30=hist[1], after60=hist[2]); res.append(row)
                f = hist[2]; print(name, s['i'], label, 'err', None if not f['amcl'] else round(f['err_m'], 2), 'cov', None if not f['amcl'] else [round(v, 2) for v in f['cov']], 'ratio', None if not f['amcl'] else round(f['ratio'], 2), 'confirm', f['worker_confirm'], flush=True)


def part_seed(w, res):
    for name in ('mc1', 'mc2d', 'mc2b'):
        z, L, S = samples(name, 5); map_server(w, write_map(z['grid'], float(z['res']), z['origin'], name))
        for s in S:
            w.scan = s['scan']; w.run(.3); amcl(w); kill('autoloc')
            spawn('autoloc', [sys.executable, '-s', '-u', '-B', HERE / 'autoloc_node.py', '--ros-args', '-p', 'publish_initialpose:=true'])
            w.result = None; w.wait(w.start.service_is_ready, 15); w.run(1.0); f = w.start.call_async(Trigger.Request()); w.wait(f.done, 5)
            got = w.wait(lambda: w.result is not None, 30); row = dict(map=name, sample=s['i'], got_result=got)
            if got:
                row.update(status=w.result['status'], published=w.result['published_initialpose'])
                if w.result['published_initialpose']:
                    for _ in range(20): w.call('request_nomotion_update'); w.run(.2)
                    row['amcl'] = judge(w, L, s['scan'], s['ref'])
            res.append(row); print(json.dumps(row)[:300], flush=True); kill('autoloc')
    # 음성: autoloc이 거부해야 하는 틀린 지도(MC 3층 12/2 지도)에서 노드를 돌린다 + 기본 문턱의 '틀린 UNIQUE'를 직접 넣으면 worker 기준이 거르는가
    mc3 = ROOT / 'local_data/raw_results/limo_runs/20261202_field_d28_afternoon_clean_1/saves2/save-527648a3c6ae4afea93471e94c012fb4/map.yaml'
    from eval import load_map
    L3 = load_map(mc3); z, _, _ = samples('mc2d', 1); bad = json.loads((D29 / 'runs/neg_mc2d_on_mc3/result.json').read_text())
    map_server(w, mc3)
    for q in [q for q in bad['rows'] if q['status'] == 'UNIQUE'][:3]:
        nb, a0, inc, rmin, rmax = z['meta'][q['i']]; scan = (z['ranges'][q['i']][:int(nb)].astype(float), a0, inc, rmax)
        w.scan = scan; w.run(.3); amcl(w); kill('autoloc')
        spawn('autoloc', [sys.executable, '-s', '-u', '-B', HERE / 'autoloc_node.py', '--ros-args', '-p', 'publish_initialpose:=true'])
        w.result = None; w.wait(w.start.service_is_ready, 15); w.run(1.0); f = w.start.call_async(Trigger.Request()); w.wait(f.done, 5); got = w.wait(lambda: w.result is not None, 30)
        row = dict(map='WRONG_MC3', sample=q['i'], node_status=None if not got else w.result['status'], node_published=None if not got else w.result['published_initialpose']); kill('autoloc')
        w.amcl = None; w.init_pose(q['x'], q['y'], q['yaw'])
        for _ in range(20): w.call('request_nomotion_update'); w.run(.2)
        row['forced_false_pose_amcl'] = judge(w, L3, scan); res.append(row); print(json.dumps(row)[:400], flush=True)


def part_corridor(w, res):
    plain = T.blank(40, 2.4); plain[:2] = plain[-2:] = True; plain[:, :2] = plain[:, -2:] = True
    doors = plain.copy()
    for x in np.arange(2.0, 38.0, 2.3):
        T.box(doors, x, 0.0, x + 0.3, 0.3); T.box(doors, x + 1.1, 2.1, x + 1.3, 2.4)
    for label, occ, over in (('corridor_a3=0.2_current', plain, {}), ('corridor_a3=0.05', plain, dict(alpha3=.05)), ('corridor_a1-4=0.05', plain, dict(alpha1=.05, alpha2=.05, alpha3=.05, alpha4=.05)),
                             ('featured_a3=0.2_current', doors, {}), ('corridor_current_repeat', plain, {})):
        grid = np.where(occ, 100, 0).astype(np.int8); map_server(w, write_map(grid, T.RES, (0.0, 0.0), 'cor_' + str(len(res))))
        L = Localizer(occ, ~occ, T.RES, (0.0, 0.0, 0.0))
        w.occ_true = occ; w.true = [14.0, 1.2, 0.0]; w.odom = [0.0, 0.0, 0.0]; w.v = 0.0; w.run(.5); amcl(w, **over); w.init_pose(14.0, 1.2, 0.0); w.run(1.0)
        track = []; w.v = 0.3; t_end = time.monotonic() + 20.0; nxt = 0.0
        while time.monotonic() < t_end:
            w.tick()
            d = w.odom[0]
            if d >= nxt and w.amcl is not None:
                nxt += 0.5; c = w.amcl.pose.covariance; track.append(dict(dist=d, cov_xx=c[0], cov_yy=c[7], cov_yaw=c[35], err_x=w.amcl.pose.pose.position.x - w.true[0], err_y=w.amcl.pose.pose.position.y - w.true[1]))
        w.v = 0.0; w.run(1.0)
        cross = next((t['dist'] for t in track if t['cov_xx'] > .25), None)
        row = dict(case=label, dist=w.odom[0], cov_xx_end=track[-1]['cov_xx'], first_dist_cov_xx_over_0p25=cross, max_abs_err_x=max(abs(t['err_x']) for t in track), track=track); res.append(row)
        print(label, 'dist %.1f cov_xx_end %.3f cross@%s max|errx| %.2f' % (row['dist'], row['cov_xx_end'], None if cross is None else round(cross, 2), row['max_abs_err_x']), flush=True)
        kill('amcl'); w.occ_true = None


def part_corridor2(w, res):
    plain = T.blank(40, 2.4); plain[:2] = plain[-2:] = True; plain[:, :2] = plain[:, -2:] = True
    irregular = plain.copy(); rng = np.random.default_rng(3); x = 2.0
    while x < 37.0:
        d = float(rng.uniform(.15, .45)); wd = float(rng.uniform(.2, .8))
        if rng.random() < .5: T.box(irregular, x, 0.0, x + wd, d)
        else: T.box(irregular, x, 2.4 - d, x + wd, 2.35)
        x += float(rng.uniform(1.0, 2.6))
    cases = [(f'{lab}#{k}', occ, over) for k in range(3) for lab, occ, over in (('plain_current', plain, {}), ('plain_a3=0.05', plain, dict(alpha3=.05)), ('irregular_current', irregular, {}), ('irregular_a3=0.05', irregular, dict(alpha3=.05)))]
    for label, occ, over in cases:
        grid = np.where(occ, 100, 0).astype(np.int8); map_server(w, write_map(grid, T.RES, (0.0, 0.0), 'c2_' + str(len(res))))
        w.occ_true = occ; w.true = [14.0, 1.2, 0.0]; w.odom = [0.0, 0.0, 0.0]; w.v = 0.0; w.run(.5); amcl(w, **over); w.init_pose(14.0, 1.2, 0.0); w.run(1.0)
        track = []; w.v = 0.3; t_end = time.monotonic() + 20.0; nxt = 0.0
        while time.monotonic() < t_end:
            w.tick(); d = w.odom[0]
            if d >= nxt and w.amcl is not None:
                nxt += 0.5; c = w.amcl.pose.covariance; track.append(dict(dist=d, cov_xx=c[0], err_x=w.amcl.pose.pose.position.x - w.true[0]))
        w.v = 0.0; w.run(1.0)
        cross = next((t['dist'] for t in track if t['cov_xx'] > .25), None)
        row = dict(case=label, cov_xx_end=track[-1]['cov_xx'], cov_xx_max=max(t['cov_xx'] for t in track), first_dist_over_0p25=cross, max_abs_err_x=max(abs(t['err_x']) for t in track), end_err_x=track[-1]['err_x'], track=track); res.append(row)
        print(label, 'cov_end %.3f max %.3f cross@%s maxerr %.2f' % (row['cov_xx_end'], row['cov_xx_max'], None if cross is None else round(cross, 2), row['max_abs_err_x']), flush=True)
        kill('amcl'); w.occ_true = None


def main():
    global RUN
    assert os.environ.get('ROS_DOMAIN_ID') == '230', 'run_iso.sh로 실행'
    RUN = Path(sys.argv[1]).resolve(); RUN.mkdir(parents=True); part = sys.argv[2]
    rclpy.init(); w = World(rclpy.create_node('autoloc_iso_world')); res = []
    try:
        {'global': part_global, 'seed': part_seed, 'corridor': part_corridor, 'corridor2': part_corridor2}[part](w, res)
    finally:
        (RUN / 'result.json').write_text(json.dumps(dict(part=part, finished=time.strftime('%F %T'), rows=res), indent=1, default=float))
        for k in list(procs): kill(k)


if __name__ == '__main__':
    main()
