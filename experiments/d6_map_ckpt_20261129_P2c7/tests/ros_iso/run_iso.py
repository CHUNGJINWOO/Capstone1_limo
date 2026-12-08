"""격리 ROS 저장·재로드 시험 실행기(Gazebo 없음). 실제 slam_toolbox + 합성 로봇 + 실제 목표 게이트 + 체크포인트 노드.

사용(run.sh가 격리 namespace·공용 잠금·ROS 환경을 준비한 뒤 호출): run_iso.py <A|B|C|D|E> <out_dir> [<A 실행 폴더>]
  A: 최초 저장·30 s 주기·무변경 생략·PAUSE/STOP 기존 저장 + 성능 측정
  B: A의 체크포인트를 map_server로 재로드(셀 대조), slam_toolbox로 pose graph 역직렬화, 잘린 파일 검출
  C: 저장 중 체크포인트 노드/SLAM 강제 종료 → 이전 정상본 보존
  D: 디스크 부족(500 MB 기준, 작은 tmpfs, 저장 중 공간 소진)
  E: 복구 뒤 자동 이동 승인·자동 임무 재개가 없는지
가짜인 것: Edge·D3 상태 메시지(/d3/central/state, /d5/edge/state — 게이트가 승인할 수 있는 정상 증거), 센서(합성). Nav2·Edge·모터 없음.
원칙: 삭제·이름 변경 없음. 잘림 시험은 새로 만든 사본에만 truncate를 쓴다. 판정 근거를 파일로 남긴다.
"""
import csv
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_toolbox.srv import DeserializePoseGraph
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

HERE = Path(__file__).resolve().parent
EXP = HERE.parents[1]
CAND = Path(os.environ.get('D5_ISO_CAND') or EXP / 'candidate').resolve()   # 시험 대상 후보(원본 또는 수정 사본)
REPO = EXP.parents[1]
sys.path.insert(0, str(CAND / 'central'))
import map_checkpoint_core as core                                   # noqa: E402
from map_checkpoint_node import grid_from_msg                        # noqa: E402

SCEN = sys.argv[1]
OUT = Path(sys.argv[2]).resolve()
SRC = Path(sys.argv[3]).resolve() if len(sys.argv) > 3 else None
TL = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SLAM_BIN = '/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node'
MAP_SERVER_BIN = '/opt/ros/humble/lib/nav2_map_server/map_server'
PROCS = {}
CHECKS = []


def log(kind, **data):
    with open(OUT / 'events.jsonl', 'a') as f:
        f.write(json.dumps({'t': time.time(), 'k': kind, **data}, ensure_ascii=False, default=str) + '\n')


def check(name, ok, detail=''):
    CHECKS.append({'name': name, 'status': 'PASS' if ok else 'FAIL', 'detail': str(detail)[:900]})
    print('[%s] %s %s' % ('PASS' if ok else 'FAIL', name, str(detail)[:400]), flush=True)
    return ok


# ---------------------------------------------------------------- 프로세스
class Proc:
    def __init__(self, name, cmd, env=None):
        self.name = name
        i = 0
        while (OUT / ('%s%s.log' % (name, '' if i == 0 else '_%d' % i))).exists():
            i += 1
        self.log_path = OUT / ('%s%s.log' % (name, '' if i == 0 else '_%d' % i))
        self.logf = open(self.log_path, 'x')
        self.p = subprocess.Popen(cmd, stdout=self.logf, stderr=subprocess.STDOUT, start_new_session=True,
                                  env=dict(os.environ, **(env or {})))
        PROCS[name] = self
        log('proc_start', name=name, pid=self.p.pid, cmd=cmd)

    @property
    def alive(self):
        return self.p.poll() is None

    def stop(self, sig=signal.SIGINT, timeout=10):
        if self.alive:
            try:
                os.killpg(self.p.pid, sig)
            except ProcessLookupError:
                pass
            try:
                self.p.wait(timeout)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGKILL)
                self.p.wait(5)
                log('forced_kill', name=self.name)
        log('proc_stop', name=self.name, rc=self.p.returncode)

    def text(self):
        return self.log_path.read_text(errors='replace')


def slam_params():
    """D3가 쓰는 integrated_slam_params.yaml을 복사해 벽시계·/scan으로만 바꾼다(원본은 읽기만)."""
    path = OUT / 'slam_params.yaml'
    if not path.exists():
        cfg = yaml.safe_load((REPO / 'capstone_ws/src/limo_capstone/config/integrated_slam_params.yaml').read_text())
        cfg['slam_toolbox']['ros__parameters'].update(use_sim_time=False, scan_topic='/scan')
        path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    return path


def start_slam(name='slam'):
    return Proc(name, [SLAM_BIN, '--ros-args', '--params-file', str(slam_params()), '-r', '__node:=slam_toolbox'])


def start_synth():
    return Proc('synth', [sys.executable, '-s', '-B', str(HERE / 'synth_robot.py')])


def start_gate():
    save_dir = OUT / 'gate_maps'
    return Proc('gate', [sys.executable, '-s', '-B', str(CAND / 'gate/goal_gate_node.py'), '--ros-args', '-p', 'use_sim_time:=false',
                         '-p', 'safety_profile:=mock', '-p', 'map_mode:=live', '-p', 'log_path:=%s' % (OUT / 'gate_log.jsonl'),
                         '-p', 'save_dir:=%s' % save_dir])


def start_ckpt(root, period=30.0, min_free_mb=500, name='ckpt'):
    """d5_central.launch.py의 checkpoint:=true가 넘기는 것과 같은 명령(시험에 필요한 주기·여유 값만 바꿀 수 있게)."""
    return Proc(name, [sys.executable, '-s', '-B', str(CAND / 'central/map_checkpoint_node.py'), '--ros-args', '-p', 'use_sim_time:=false',
                       '-p', 'checkpoint_dir:=%s' % root, '-p', 'period_s:=%s' % float(period), '-p', 'min_free_mb:=%d' % min_free_mb])


# ---------------------------------------------------------------- 관측 노드
class Orch(Node):
    def __init__(self):
        super().__init__('iso_orchestrator')
        self.session = 'isoS1' + '0' * 27
        self.fake_on = False
        self.gate = None
        self.map = None
        self.maps = {}                      # digest → Grid(관측한 /map 모든 버전)
        self.map_times, self.pose_samples, self.tf_times, self.truth = [], [], [], None
        self.gate_events, self.goal_results, self.edge_ops, self.explore_msgs, self.cmd_msgs = [], [], [], [], []
        self.ckpt_roots, self.ckpt_seen, self.status_log, self._status_mtime = [], {}, [], {}
        self.create_subscription(OccupancyGrid, '/map', self.on_map, TL)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.on_pose, 50)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 200)
        self.create_subscription(PoseStamped, '/synth/truth', lambda m: setattr(self, 'truth', m), 20)
        self.create_subscription(String, '/d5/gate/status', self.on_gate, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                                                      durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/d5/gate/events', lambda m: self.rec(self.gate_events, json.loads(m.data), 'gate_event'), 50)
        self.create_subscription(String, '/d5/goal/result', lambda m: self.rec(self.goal_results, json.loads(m.data), 'goal_result'), 50)
        self.create_subscription(String, '/d5/operator/edge', lambda m: self.rec(self.edge_ops, m.data, 'edge_op'), 20)
        self.create_subscription(Bool, '/explore/resume', lambda m: self.rec(self.explore_msgs, bool(m.data), 'explore_resume'), 20)
        for topic in ('/cmd_vel', '/central/cmd_vel', '/cmd_vel_nav', '/cmd_vel_raw'):
            self.create_subscription(Twist, topic, lambda m, t=topic: self.rec(self.cmd_msgs, t, 'cmd'), 20)
        self.cmd = self.create_publisher(String, '/synth/cmd', TL)
        self.op = self.create_publisher(String, '/d5/operator/request', 20)
        tlq = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.central_pub = self.create_publisher(String, '/d3/central/state', tlq)
        self.edge_pub = self.create_publisher(String, '/d5/edge/state', 1)
        self.create_timer(0.05, self.fake_inputs)

    def rec(self, bucket, value, kind):
        bucket.append((time.time(), value))
        if kind != 'cmd':
            log(kind, v=value)

    def fake_inputs(self):
        """목표 게이트(mock 프로파일)가 승인할 수 있는 정상 상태를 만든다. 모두 시험용 가짜이며 실제 Edge가 아니다."""
        if not self.fake_on:
            return
        now = time.monotonic()
        self.central_pub.publish(String(data=json.dumps({
            'central_session': self.session, 'edge_session': ['edge-7', 1], 'edge_boot_id': '7',
            'block_reasons': ['OFFLINE_PROFILE_NO_MOTION'], 'sensor_input_fresh': True})))
        safety = {'state': 'NORMAL', 'safety_state': 'NORMAL', 'cmd_blocked': False, 'fault_latched': False, 'boot_id': 'sg1',
                  'fault_epoch': 1, 'fault_epoch_pending': 0, 'status_seq': 10, 'order_ok': True, 'order_problem': None,
                  'require_operator_unlatch': True, 'enable_auto_reverse': False, 'publishers': 1, 'age_s': 0.05, 'not_ready': [],
                  'cmd_input': {'state': 'BOUND', 'allowed': ['fleet_motion_watchdog']}}
        watchdog = {'state': 'MOTION_AUTHORIZED', 'reason': '', 'boot_id': 'wd1', 'trips': 0, 'ready_to_submit': True,
                    'shutting_down': False, 'publishers': 1, 'order_ok': True, 'order_problem': None, 'age_s': 0.05}
        self.edge_pub.publish(String(data=json.dumps({
            'link_connected': True, 't_mono': now, 'writer_fault': {},
            'binder': {'edge_heartbeat_age_s': 0.02, 'binder_state': 'STANDBY', 'binder_reason': '', 'edge_boot_id': '7',
                       'edge_fault_epoch': 3, 'edge_state': 'DRIVING'},
            'safety': safety, 'watchdog': watchdog, 'clock_gate': {'ok': True, 'reason': 'OK'},
            'edge_gate_watch': {'topic': '/fleet/motion_watchdog/status', 'timeout_ms': 600, 'edge_boot_id': '7', 'age_s': 0.1},
            'declared': {'edge_profile': 'mock', 'edge_chrony': 'synthetic', 'central_chrony': 'synthetic', 'filter': 'latest',
                         'session_id': 'ck1', 'age_s': 0.1}, 'sim_clock': None})))

    def on_gate(self, m):
        d = json.loads(m.data)
        prev = (self.gate or {}).get('mapping'), (self.gate or {}).get('armed')
        self.gate = d
        if (d.get('mapping'), d.get('armed')) != prev:
            log('gate', mapping=d.get('mapping'), armed=d.get('armed'), invalidation=d.get('last_invalidation'))

    def on_map(self, m):
        g = grid_from_msg(m)
        self.map = g
        self.maps.setdefault(g.digest, g)
        self.map_times.append((time.time(), g.digest))

    def on_pose(self, m):
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pose_samples.append((time.time(), stamp))

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                self.tf_times.append(time.time())

    # ---- 도구 ----
    def drive(self, run, speed=0.4):
        self.cmd.publish(String(data=json.dumps({'run': run, 'speed': speed})))
        log('drive', run=run, speed=speed)

    def operator(self, **d):
        self.op.publish(String(data=json.dumps(d)))
        log('operator', **d)

    def watch(self, root):
        self.ckpt_roots.append(Path(root))

    def poll_ckpt(self):
        now = time.time()
        for root in self.ckpt_roots:
            try:
                for sdir in root.iterdir():
                    if sdir.is_dir():
                        for d in sdir.iterdir():
                            if d.name.startswith('ckpt_') and str(d) not in self.ckpt_seen:
                                self.ckpt_seen[str(d)] = now
                                log('ckpt_dir', path=str(d))
                st = root / 'STATUS.json'
                if st.exists():
                    mt = st.stat().st_mtime_ns
                    if self._status_mtime.get(root) != mt:
                        self._status_mtime[root] = mt
                        data = json.loads(st.read_text())
                        self.status_log.append((now, str(root), data))
                        log('status', root=str(root), data=data)
            except (OSError, ValueError):
                pass

    def spin(self, seconds, step=0.02):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=step)
            self.poll_ckpt()

    def until(self, pred, timeout, step=0.02):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=step)
            self.poll_ckpt()
            v = pred()
            if v:
                return v
        return None

    def confirmed(self, root, trigger=None):
        out = []
        for d in sorted(Path(root).glob('*/ckpt_*')):
            if d.name.endswith('.staging'):
                continue
            try:
                m = json.loads((d / 'manifest.json').read_text())
            except (OSError, ValueError):
                continue
            if trigger is None or m['trigger'] == trigger:
                out.append((d, m))
        return sorted(out, key=lambda x: x[1]['times']['started_wall'])


# ---------------------------------------------------------------- 자원 측정
class Sampler(threading.Thread):
    """0.5 s마다 시험 프로세스(자식 포함)와 map_saver_cli의 CPU 시간·RSS, 체크포인트 폴더 크기를 기록."""

    def __init__(self, roots_fn):
        super().__init__(daemon=True)
        self.stop_evt = threading.Event()
        self.roots_fn = roots_fn
        self.f = open(OUT / 'resources.csv', 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'name', 'pid', 'cpu_ticks', 'rss_kb'])
        self.hz = os.sysconf('SC_CLK_TCK')
        self.disk = open(OUT / 'disk_usage.csv', 'w')
        self.disk.write('t,root,bytes\n')

    def run(self):
        while not self.stop_evt.wait(0.5):
            t = time.time()
            procs = {}
            for entry in os.listdir('/proc'):
                if not entry.isdigit():
                    continue
                try:
                    stat = Path('/proc', entry, 'stat').read_text()
                    after = stat[stat.rindex(')') + 2:].split()
                    ppid, ticks, rss = int(after[1]), int(after[11]) + int(after[12]), int(after[21]) * os.sysconf('SC_PAGE_SIZE') // 1024
                    cmd = Path('/proc', entry, 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
                except (OSError, ValueError, IndexError):
                    continue
                procs[int(entry)] = (ppid, ticks, rss, cmd)
            names = {p.p.pid: n for n, p in list(PROCS.items()) if p.alive}
            for pid, (ppid, ticks, rss, cmd) in procs.items():
                name = names.get(pid)
                if name is None and 'map_saver_cli' in cmd:
                    name = 'map_saver_cli'
                if name:
                    self.w.writerow(['%.2f' % t, name, pid, ticks, rss])
            for root in self.roots_fn():
                try:
                    size = sum(p.stat().st_size for p in Path(root).rglob('*') if p.is_file())
                    self.disk.write('%.2f,%s,%d\n' % (t, root, size))
                except OSError:
                    pass
            self.f.flush()
            self.disk.flush()

    def close(self):
        self.stop_evt.set()
        self.join(3)
        self.f.close()
        self.disk.close()


# ---------------------------------------------------------------- 지도 비교
def pgm_grid_classes(yaml_path):
    meta = yaml.safe_load(Path(yaml_path).read_text())
    img = np.flipud(core.read_pgm(Path(yaml_path).parent / meta['image'])).astype(float)
    p = (255.0 - img) / 255.0
    c = np.full(img.shape, -1, dtype=np.int8)
    c[p < meta['free_thresh']] = 0
    c[p > meta['occupied_thresh']] = 1
    return c, meta


def agreement(ref_c, ref_res, ref_origin, other):
    """기준 지도의 알려진 칸(자유·점유)마다 같은 월드 좌표의 다른 지도 분류가 같은 비율."""
    oc = other.classes()
    js, is_ = np.nonzero(ref_c >= 0)
    if len(js) == 0:
        return {'compared': 0}
    wx = ref_origin[0] + (is_ + 0.5) * ref_res
    wy = ref_origin[1] + (js + 0.5) * ref_res
    oi = np.floor((wx - other.origin[0]) / other.resolution).astype(int)
    oj = np.floor((wy - other.origin[1]) / other.resolution).astype(int)
    inside = (oi >= 0) & (oj >= 0) & (oi < other.width) & (oj < other.height)
    vals = np.full(len(js), -1, dtype=np.int8)
    vals[inside] = oc[oj[inside], oi[inside]]
    ref = ref_c[js, is_]
    same = vals == ref
    occ = ref == 1
    return {'compared': int(len(js)), 'same_fraction': round(float(same.mean()), 5), 'occupied_same_fraction':
            None if not occ.any() else round(float(same[occ].mean()), 5), 'ref_known': int((ref_c >= 0).sum()),
            'other_known': int((oc >= 0).sum()), 'exact_array_equal': bool(ref_c.shape == oc.shape and np.array_equal(ref_c, oc))}


def gate_save_matches(orch, base):
    c, meta = pgm_grid_classes(base + '.yaml')
    for g in list(orch.maps.values())[::-1]:
        if c.shape == (g.height, g.width) and np.array_equal(c, g.classes()):
            return True, {'free_thresh': meta['free_thresh'], 'cells': {k: int((c == v).sum()) for k, v in
                                                                       (('unknown', -1), ('free', 0), ('occupied', 1))}}
    return False, {'free_thresh': meta['free_thresh']}


def window_stats(orch, windows):
    """저장 구간과 그 밖에서 SLAM 처리(/pose)·TF(map→odom)·/map 간격과 /pose 지연을 비교."""
    def inside(t):
        return any(a <= t <= b for a, b in windows)

    out = {}
    for name, times in (('pose', [t for t, _ in orch.pose_samples]), ('tf_map_odom', orch.tf_times), ('map', [t for t, _ in orch.map_times])):
        gaps_in, gaps_out = [], []
        for a, b in zip(times, times[1:]):
            (gaps_in if inside(b) or inside(a) else gaps_out).append(b - a)
        out[name + '_gap_s'] = {k: None if not v else {'n': len(v), 'median': round(float(np.median(v)), 4),
                                                       'p95': round(float(np.percentile(v, 95)), 4), 'max': round(float(max(v)), 4)}
                                for k, v in (('during_save', gaps_in), ('outside', gaps_out))}
    lat_in = [(a - s) for a, s in orch.pose_samples if inside(a)]
    lat_out = [(a - s) for a, s in orch.pose_samples if not inside(a)]
    out['pose_latency_s'] = {k: None if not v else {'n': len(v), 'median': round(float(np.median(v)), 4),
                                                    'p95': round(float(np.percentile(v, 95)), 4), 'max': round(float(max(v)), 4)}
                             for k, v in (('during_save', lat_in), ('outside', lat_out))}
    return out


def tool(*args):
    r = subprocess.run([sys.executable, '-s', '-B', str(CAND / 'central/map_checkpoint_tool.py'), *map(str, args)],
                       capture_output=True, text=True, timeout=30)
    try:
        return r.returncode, json.loads(r.stdout)
    except ValueError:
        return r.returncode, {'raw': r.stdout[-300:], 'err': r.stderr[-300:]}


def all_confirmed_valid(root):
    bad = []
    n = 0
    for d in Path(root).glob('*/ckpt_*'):
        if d.name.endswith('.staging'):
            continue
        n += 1
        try:
            core.CheckpointStore.verify(d)
        except core.CheckpointError as exc:
            bad.append('%s:%s' % (d.name, exc.code))
    return n, bad


def save_observed(orch, entries):
    obs = OUT / 'observed_maps'
    obs.mkdir(exist_ok=True)
    for _, m in entries:
        dg = m['integrity']['raster_matches_map_digest']
        g = orch.maps.get(dg)
        if g is not None and not (obs / (dg + '.npz')).exists():
            np.savez_compressed(obs / (dg + '.npz'), data=np.frombuffer(g.data, dtype=np.int8).reshape(g.height, g.width),
                                res=g.resolution, origin=g.origin)


# ---------------------------------------------------------------- A
def scen_a(orch):
    root = OUT / 'ckpt'
    root.mkdir()
    orch.watch(root)
    start_synth()
    slam = start_slam()
    start_gate()
    t_start = time.time()
    start_ckpt(root)
    orch.fake_on = True
    first_map = orch.until(lambda: orch.map is not None and (time.time()), 60)
    check('slam_toolbox_published_map', bool(first_map), {'known': None if orch.map is None else int((orch.map.classes() >= 0).sum())})
    first = orch.until(lambda: orch.confirmed(root) or not PROCS['ckpt'].alive, 60) and orch.confirmed(root)
    check('checkpoint_node_alive', PROCS['ckpt'].alive, PROCS['ckpt'].text()[-400:])
    t_first = time.time()
    ok = bool(first) and first[0][1]['integrity']['serialize_result_code'] == 0
    check('T1_first_checkpoint_confirmed', ok, first and {'dir': first[0][0].name, 'trigger': first[0][1]['trigger'],
          'seconds_after_first_map': round(t_first - (first_map or t_start), 2), 'bytes': {k: v['size'] for k, v in first[0][1]['files'].items()}})
    orch.until(lambda: orch.gate and orch.gate.get('map'), 15)
    orch.operator(op='arm', operator='iso-admin', central_session=orch.session)
    armed = orch.until(lambda: orch.gate and orch.gate.get('armed'), 10)
    check('gate_armed_with_fake_evidence', bool(armed), orch.gate and {k: orch.gate.get(k) for k in ('block_reasons', 'last_reject')})
    orch.operator(op='mapping', action='start')
    check('mapping_running', bool(orch.until(lambda: orch.gate['mapping'] == 'RUNNING', 10)), orch.gate.get('mapping'))
    t_run = time.time()
    orch.drive(True, 0.4)
    orch.spin(125)
    periodic = [m['times']['started_wall'] for _, m in orch.confirmed(root, 'PERIODIC')]
    intervals = [round(b - a, 2) for a, b in zip(periodic, periodic[1:])]
    check('T2_periodic_30s', len([i for i in intervals if 28.5 <= i <= 33.0]) >= 3 and all(i >= 28.5 for i in intervals),
          {'intervals_s': intervals, 'count': len(periodic)})
    # PAUSE — 기존 게이트 저장 + 전환 체크포인트
    orch.operator(op='mapping', action='pause')
    orch.drive(False)
    paused = orch.until(lambda: orch.gate['mapping'] == 'PAUSED', 20)
    check('mapping_paused', bool(paused), orch.gate.get('mapping'))
    on_pause = orch.until(lambda: orch.confirmed(root, 'ON_PAUSE'), 25)
    check('transition_checkpoint_on_pause', bool(on_pause), on_pause and on_pause[-1][1]['consistency'])
    orch.spin(3)
    n = len(orch.gate_events)
    orch.operator(op='save', name='pause_map')
    got = orch.until(lambda: [e for _, e in orch.gate_events[n:] if e.get('type') in ('save_result', 'save_rejected')], 30)
    ev = got[0] if got else None
    m_ok, detail = gate_save_matches(orch, ev['path']) if ev and ev.get('ok') else (False, ev)
    check('T9_existing_pause_save_works', bool(ev) and ev.get('type') == 'save_result' and ev.get('ok') and m_ok, detail)
    # 무변경 75 s: 마지막 확정본이 현재 지도와 같아진 뒤부터 잰다(전환 직후 지도가 한 번 더 바뀌면 그 저장은 정상 동작)
    settled = orch.until(lambda: orch.confirmed(root) and orch.confirmed(root)[-1][1]['integrity']['raster_matches_map_digest']
                         == orch.map.digest, 45)
    log('settled_before_unchanged_window', ok=bool(settled))
    orch.spin(3)
    digest0 = orch.map.digest
    n_before = len(orch.confirmed(root))
    t0 = time.time()
    orch.spin(75)
    digests = {d for t, d in orch.map_times if t >= t0}
    new = orch.confirmed(root)[n_before:]
    check('T3_unchanged_map_not_saved', n_before > 0 and PROCS['ckpt'].alive and digests <= {digest0} and not new,
          {'map_versions_in_window': len(digests | {digest0}), 'map_messages': sum(1 for t, _ in orch.map_times if t >= t0),
           'new_checkpoints': [d.name for d, _ in new], 'window_s': 75})
    # 재개 → STOP
    if not orch.gate.get('armed'):
        orch.operator(op='arm', operator='iso-admin', central_session=orch.session)
        orch.until(lambda: orch.gate.get('armed'), 10)
    orch.operator(op='mapping', action='resume')
    check('mapping_resumed', bool(orch.until(lambda: orch.gate['mapping'] == 'RUNNING', 10)), orch.gate.get('mapping'))
    orch.drive(True, 0.8)
    orch.spin(45)
    orch.operator(op='mapping', action='stop')
    orch.drive(False)
    stopped = orch.until(lambda: orch.gate['mapping'] == 'STOPPED', 20)
    on_stop = orch.until(lambda: orch.confirmed(root, 'ON_STOP'), 25)
    check('transition_checkpoint_on_stop', bool(stopped and on_stop), on_stop and on_stop[-1][1]['consistency'])
    orch.spin(3)
    n = len(orch.gate_events)
    orch.operator(op='save', name='final_map')
    got = orch.until(lambda: [e for _, e in orch.gate_events[n:] if e.get('type') in ('save_result', 'save_rejected')], 30)
    ev = got[0] if got else None
    m_ok, detail = gate_save_matches(orch, ev['path']) if ev and ev.get('ok') else (False, ev)
    check('T9_existing_stop_save_works', bool(ev) and ev.get('ok') and m_ok, detail)
    entries = orch.confirmed(root)
    cnt, bad = all_confirmed_valid(root)
    check('all_checkpoints_verify', cnt > 0 and not bad, {'confirmed': cnt, 'bad': bad})
    failed = [d for d in root.glob('*/ckpt_*.staging')]
    check('no_failed_attempts_in_normal_run', not failed, [str(d) for d in failed])
    save_observed(orch, entries)
    check('no_motion_commands_published', not orch.cmd_msgs and orch.count_publishers('/central/cmd_vel') == 0,
          {'cmd_msgs': len(orch.cmd_msgs)})
    windows, per = [], []
    for d, m in entries:
        t_dir = orch.ckpt_seen.get(str(d.with_name(d.name + '.staging')))
        t_done = orch.ckpt_seen.get(str(d))
        windows.append((m['times']['started_wall'], m['times']['finished_wall']))
        per.append({'dir': d.name, 'trigger': m['trigger'], 'consistency': m['consistency'], 'duration_s': m['times']['duration_s'],
                    'staging_to_confirmed_s': None if not (t_dir and t_done) else round(t_done - t_dir, 3),
                    'bytes': {k: v['size'] for k, v in m['files'].items()}, 'total_bytes': sum(v['size'] for v in m['files'].values()),
                    'cells': m['integrity']['cells'], 'frame': m['frame']})
    json.dump({'checkpoints': per, 'slam_timing': window_stats(orch, windows), 'slam_alive_at_end': slam.alive,
               'run_start': t_start, 'mapping_start': t_run}, open(OUT / 'metrics_A.json', 'w'), ensure_ascii=False, indent=1)


# ---------------------------------------------------------------- B
def deserialize_into_fresh_slam(orch, prefix, label, with_synth_fallback=True, wait_s=25):
    """새 slam_toolbox에 pose graph를 읽혀 지도가 나오는지. 반환 (결과 dict, Grid 또는 None)."""
    orch.maps.clear()
    orch.map = None
    slam = start_slam('slam_' + label)
    cli = orch.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
    res = {'label': label, 'prefix': str(prefix)}
    if not orch.until(lambda: cli.service_is_ready() or not slam.alive, 30) or not slam.alive:
        res['error'] = 'service not ready / slam exited rc=%s' % slam.p.poll()
        slam.stop()
        orch.destroy_client(cli)
        return res, None
    orch.spin(1.0)
    orch.maps.clear()
    orch.map = None
    req = DeserializePoseGraph.Request()
    req.filename = str(prefix)
    req.match_type = DeserializePoseGraph.Request.START_AT_FIRST_NODE
    t0 = time.time()
    fut = cli.call_async(req)
    orch.until(lambda: fut.done() or not slam.alive, 20)
    res['service_returned'] = fut.done()
    got = orch.until(lambda: orch.map is not None or not slam.alive, 12)
    synth = None
    if (orch.map is None) and slam.alive and with_synth_fallback:
        synth = start_synth()                                   # 지도 발행에 스캔이 필요한 경우(정지 상태 합성 입력)
        orch.until(lambda: orch.map is not None or not slam.alive, wait_s - 12)
        res['needed_synth_input'] = True
    res['seconds_to_map'] = None if orch.map is None else round(time.time() - t0, 2)
    res['slam_alive_after'] = slam.alive
    res['slam_rc'] = slam.p.poll()
    grid = orch.map
    if synth:
        synth.stop()
    slam.stop()
    orch.destroy_client(cli)
    text = slam.text()
    res['log_errors'] = [ln for ln in text.splitlines() if any(k in ln for k in
                         ('ERROR', 'FATAL', 'Failed', 'failed', 'exception', 'what()', 'terminate', 'Segmentation', 'Aborted'))][:8]
    orch.spin(1.0)
    return res, grid


def reload_with_map_server(orch, yaml_path, label):
    orch.maps.clear()
    orch.map = None
    ms = Proc('map_server_' + label, [MAP_SERVER_BIN, '--ros-args', '-p', 'yaml_filename:=%s' % yaml_path, '-r', '__node:=map_server'])
    cli = orch.create_client(ChangeState, '/map_server/change_state')
    orch.until(lambda: cli.service_is_ready(), 20)
    for tr in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        f = cli.call_async(ChangeState.Request(transition=Transition(id=tr)))
        orch.until(lambda: f.done(), 15)
    got = orch.until(lambda: orch.map is not None, 20)
    grid = orch.map if got else None
    ms.stop()
    orch.destroy_client(cli)
    orch.spin(1.0)
    return grid


def scen_b(orch):
    entries = orch.confirmed(SRC / 'ckpt')
    check('source_checkpoints_present', len(entries) >= 3, [d.name for d, _ in entries])
    pick = {}
    for d, m in entries:
        if m['trigger'] == 'ON_PAUSE':
            pick['on_pause'] = (d, m)
        if m['trigger'] == 'ON_STOP':
            pick['on_stop'] = (d, m)
    skewed = [(d, m) for d, m in entries if m['trigger'] == 'PERIODIC' and m['consistency']['level'] != 'CONSISTENT']
    if skewed:
        pick['periodic_skewed'] = skewed[len(skewed) // 2]
    results = {}
    for label, (d, m) in pick.items():
        ref_c, meta = pgm_grid_classes(d / 'map.yaml')
        dg = m['integrity']['raster_matches_map_digest']
        obs = np.load(SRC / 'observed_maps' / (dg + '.npz')) if (SRC / 'observed_maps' / (dg + '.npz')).exists() else None
        g = reload_with_map_server(orch, d / 'map.yaml', label)
        ok = False
        info = {'loaded': g is not None, 'consistency': m['consistency']['level']}
        if g is not None and obs is not None:
            oc = core.Grid(int(obs['data'].shape[1]), int(obs['data'].shape[0]), float(obs['res']), tuple(obs['origin']), 'map', 0,
                           obs['data'].astype(np.int8).tobytes()).classes()
            lc = g.classes()
            info.update(vs_observed_mismatch=None if oc.shape != lc.shape else int((oc != lc).sum()),
                        vs_pgm_mismatch=None if ref_c.shape != lc.shape else int((ref_c != lc).sum()),
                        origin=[g.origin, tuple(float(v) for v in obs['origin'])], shape=lc.shape)
            ok = info['vs_observed_mismatch'] == 0 and info['vs_pgm_mismatch'] == 0 and \
                abs(g.origin[0] - float(obs['origin'][0])) < 0.01 and abs(g.origin[1] - float(obs['origin'][1])) < 0.01
        check('T4_map_server_reload_cells_%s' % label, ok, info)
        res, rg = deserialize_into_fresh_slam(orch, d / 'graph', label)
        if rg is not None:
            res['agreement_with_checkpoint_raster'] = agreement(ref_c, float(meta['resolution']), meta['origin'], rg)
        results[label] = res
        a = res.get('agreement_with_checkpoint_raster') or {}
        check('T5_posegraph_deserialize_%s' % label, rg is not None and res.get('slam_alive_after') and a.get('same_fraction', 0) >= 0.95,
              res)
    # T6 잘린 파일
    base_d, base_m = pick.get('on_pause') or entries[-1]
    ref_c, meta = pgm_grid_classes(base_d / 'map.yaml')
    cases = [('posegraph_half', 'graph.posegraph', 0.5, None), ('posegraph_minus64', 'graph.posegraph', None, 64),
             ('data_half', 'graph.data', 0.5, None), ('data_minus64', 'graph.data', None, 64)]
    for label, name, frac, cut in cases:
        copy_root = OUT / 'truncated' / label / base_m['session']['central_session']
        copy_dir = copy_root / base_d.name
        shutil.copytree(base_d, copy_dir)
        size = (copy_dir / name).stat().st_size
        new = int(size * frac) if frac else size - cut
        with open(copy_dir / name, 'r+b') as f:                 # 이번 실행에서 만든 사본만 자른다
            f.truncate(new)
        rc, out = tool('verify', copy_dir)
        check('T6_manifest_verify_detects_%s' % label, rc != 0 and 'HASH_MISMATCH' in json.dumps(out), {'rc': rc, 'out': out.get('reason')})
        res, rg = deserialize_into_fresh_slam(orch, copy_dir / 'graph', 'trunc_' + label, with_synth_fallback=True, wait_s=20)
        if rg is not None:
            res['agreement_with_checkpoint_raster'] = agreement(ref_c, float(meta['resolution']), meta['origin'], rg)
        a = res.get('agreement_with_checkpoint_raster') or {}
        silent = rg is not None and res.get('slam_alive_after') and a.get('same_fraction', 0) >= 0.5 and not res.get('log_errors')
        res.update(original_bytes=size, truncated_bytes=new, classification='SILENT_LOAD' if silent else 'RECOVERY_FAILURE_OBSERVABLE')
        results['truncated_' + label] = res
        check('T6_slam_recovery_failure_observable_%s' % label, not silent, res)
    json.dump(results, open(OUT / 'metrics_B.json', 'w'), ensure_ascii=False, indent=1, default=str)


# ---------------------------------------------------------------- C
def pids_with(word):
    out = []
    for p in os.listdir('/proc'):
        if p.isdigit():
            try:
                if word in Path('/proc', p, 'cmdline').read_bytes():
                    out.append(int(p))
            except OSError:                                   # 목록을 읽는 사이에 끝난 프로세스
                pass
    return out


def scen_c(orch):
    root = OUT / 'ckpt'
    root.mkdir()
    orch.watch(root)
    start_synth()
    slam = start_slam()
    start_gate()                                             # 체크포인트 노드는 게이트 상태의 세션·지도 정보를 쓴다
    orch.fake_on = True
    node = start_ckpt(root, period=5.0, min_free_mb=0)
    orch.until(lambda: orch.map is not None, 60)
    orch.drive(True, 0.8)
    check('baseline_checkpoint', bool(orch.until(lambda: len(orch.confirmed(root)) >= 3, 90)), len(orch.confirmed(root)))
    trials = []
    for phase in ('staging', 'staging', 'pgm', 'pgm'):
        info = None
        for attempt in range(1, 4):                           # 저장이 먼저 끝나 구간을 놓치면 같은 구간을 다시 시도(최대 3회)
            seen = set(orch.ckpt_seen)
            target = orch.until(lambda: [Path(p) for p in orch.ckpt_seen if p not in seen and p.endswith('.staging')], 40, step=0.002)
            if not target:
                continue
            staging = target[0]
            if phase == 'pgm':
                orch.until(lambda: (staging / 'map.pgm').exists() or not staging.exists(), 20, step=0.001)
            before = {d: m for d, m in orch.confirmed(root)}
            os.kill(node.p.pid, signal.SIGKILL)
            files = sorted(p.name for p in staging.iterdir()) if staging.exists() else None
            node.p.wait(5)
            orch.spin(1.5)
            savers = pids_with(b'map_saver_cli')
            finalized_anyway = not staging.exists()
            n, bad = all_confirmed_valid(root)
            preserved = all(d.exists() for d in before) and not bad
            node = start_ckpt(root, period=5.0, min_free_mb=0)
            orch.until(lambda: finalized_anyway or (staging / 'status.json').exists(), 20)
            status = None if finalized_anyway or not (staging / 'status.json').exists() else json.loads((staging / 'status.json').read_text())
            count_now = len(orch.confirmed(root))
            resumed = orch.until(lambda: len(orch.confirmed(root)) > count_now, 40)
            info = {'phase': phase, 'attempt': attempt, 'files_at_kill': files, 'completed_before_kill': finalized_anyway,
                    'staging_status': status, 'previous_confirmed': len(before), 'verify_bad': bad, 'orphan_map_saver': savers,
                    'resumed_after_restart': bool(resumed), 'preserved': preserved}
            trials.append(info)
            if not finalized_anyway:
                break
        ok = bool(info) and not info['completed_before_kill'] and info['preserved'] and not info['orphan_map_saver'] \
            and info['resumed_after_restart'] and (info['staging_status'] or {}).get('status') in ('INTERRUPTED', 'FAILED')
        check('T7_kill_during_%s_keeps_previous' % phase, ok, info)
    # SLAM 강제 종료(그래프 사망 모사) 중 저장
    orch.spin(6)
    seen = set(orch.ckpt_seen)
    target = orch.until(lambda: [Path(p) for p in orch.ckpt_seen if p not in seen and p.endswith('.staging')], 40, step=0.002)
    if target:
        staging = target[0]
        orch.until(lambda: (staging / 'map.pgm').exists() or not staging.exists(), 20, step=0.001)   # serialize 구간 노림
        before = len(orch.confirmed(root))
        os.kill(slam.p.pid, signal.SIGKILL)
        t_kill = time.time()
        files = sorted(p.name for p in staging.iterdir()) if staging.exists() else None
        res = orch.until(lambda: (staging / 'status.json').exists() or not staging.exists(), 40)
        status = json.loads((staging / 'status.json').read_text()) if staging.exists() and (staging / 'status.json').exists() else None
        n, bad = all_confirmed_valid(root)
        info = {'files_at_kill': files, 'status': status, 'completed_before_kill': not staging.exists(), 'confirmed_before': before,
                'confirmed_after': n, 'verify_bad': bad, 'seconds_to_result': round(time.time() - t_kill, 2), 'node_alive': node.alive}
        trials.append({'phase': 'slam_killed', **info})
        check('T7_slam_killed_during_save_keeps_previous', not bad and n == before and (status or {}).get('status') == 'FAILED' and node.alive,
              info)
    else:
        check('T7_slam_kill_target', False, 'no new staging')
    rc, latest = tool('latest', root)
    check('T7_latest_valid_after_failures', rc == 0, latest)
    json.dump(trials, open(OUT / 'metrics_C.json', 'w'), ensure_ascii=False, indent=1)


# ---------------------------------------------------------------- D
def mount_tmpfs(path, size):
    path.mkdir()
    subprocess.run(['mount', '-t', 'tmpfs', '-o', 'size=%d' % size, 'ckpt-disk', str(path)], check=True)


def free_bytes(path):
    s = os.statvfs(path)
    return s.f_bavail * s.f_frsize


def last_node_result(proc):
    lines = [ln for ln in proc.text().splitlines() if 'checkpoint ' in ln and ('CONFIRMED' in ln or 'FAILED' in ln or 'SKIPPED' in ln)]
    return lines


def scen_d(orch):
    start_synth()
    slam = start_slam()
    start_gate()
    orch.fake_on = True
    orch.until(lambda: orch.map is not None, 60)
    orch.drive(True, 0.8)
    orch.spin(60)
    orch.drive(False)
    orch.spin(5)
    results = {}
    # D1: 500 MB 기준 — 작은 디스크에서는 아무것도 만들지 않고 건너뜀
    m1 = OUT / 'disk_500mb'
    mount_tmpfs(m1, 64 * 1024 * 1024)
    root = m1 / 'ckpt'
    root.mkdir()
    orch.watch(root)
    node = start_ckpt(root, period=5.0, min_free_mb=500, name='ckpt_500')
    orch.until(lambda: 'LOW_DISK' in node.text() or 'checkpoint CONFIRMED' in node.text(), 60)
    orch.spin(2)
    st = json.loads((root / 'STATUS.json').read_text()) if (root / 'STATUS.json').exists() else None
    made = [str(p) for p in root.glob('*/ckpt_*')]
    check('T8_low_disk_500mb_skips_without_files', bool(st) and st.get('code') == 'LOW_DISK' and not made, {'status': st, 'made': made,
          'free': free_bytes(m1)})
    node.stop()
    results['low_disk_500'] = {'status': st, 'made': made}
    pressure_confirmed = []
    for level in ('during_raster', 'during_posegraph', 'during_data'):
        mnt = OUT / ('disk_' + level)
        mount_tmpfs(mnt, 128 * 1024 * 1024)
        root = mnt / 'ckpt'
        root.mkdir()
        orch.watch(root)
        if not slam.alive:
            slam = start_slam('slam_restart')
            orch.maps.clear()
            orch.map = None
            orch.until(lambda: orch.map is not None, 60)
            orch.drive(True, 0.8)
            orch.spin(45)
            orch.drive(False)
            orch.spin(5)
        node = start_ckpt(root, period=20.0, min_free_mb=0, name='ckpt_good_' + level)
        good = orch.until(lambda: orch.confirmed(root), 60)
        node.stop()
        if not good:
            check('T8_baseline_%s' % level, False, last_node_result(node))
            continue
        d, m = good[-1]
        size = {k: v['size'] for k, v in m['files'].items()}
        r, p, q = size['yaml'] + size['pgm'], size['posegraph'], size['data']
        target = {'during_raster': r // 2, 'during_posegraph': r + p // 2, 'during_data': r + p + q // 2}[level]
        page = 4096
        target = max(page * 2, (target // page) * page)
        filler = free_bytes(mnt) - target
        fd = os.open(mnt / 'filler.bin', os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        os.posix_fallocate(fd, 0, filler)
        os.close(fd)
        free_before = free_bytes(mnt)
        n_before = len(orch.confirmed(root))
        node = start_ckpt(root, period=20.0, min_free_mb=0, name='ckpt_full_' + level)
        orch.until(lambda: any(x in node.text() for x in ('checkpoint CONFIRMED', 'checkpoint FAILED', 'LOW_DISK')), 60)
        orch.spin(3)
        n_after = len(orch.confirmed(root))
        _, bad = all_confirmed_valid(root)
        staging = [{'dir': s.name, 'files': {f.name: f.stat().st_size for f in s.iterdir() if f.is_file()},
                    'status': json.loads((s / 'status.json').read_text()) if (s / 'status.json').exists() and (s / 'status.json').stat().st_size else None}
                   for s in root.glob('*/ckpt_*.staging')]
        info = {'level': level, 'good_sizes': size, 'free_before': free_before, 'free_after': free_bytes(mnt),
                'node_result': last_node_result(node)[-3:], 'staging': staging, 'confirmed_before': n_before, 'confirmed_after': n_after,
                'previous_bad': bad, 'slam_alive': slam.alive, 'node_alive': node.alive,
                'slam_log_tail': [ln for ln in slam.text().splitlines() if any(k in ln for k in ('ERROR', 'rror', 'what', 'terminate'))][-6:]}
        results[level] = info
        if n_after > n_before:
            pressure_confirmed.append((level, orch.confirmed(root)[-1][0]))
        check('T8_%s_keeps_previous_good' % level, (d / 'manifest.json').exists() and not bad, info)
        check('T8_%s_no_false_confirm' % level, n_after == n_before, {'new_confirmed': n_after - n_before})
        node.stop()
    if slam.alive:
        slam.stop()
    orch.spin(2)
    for level, d in pressure_confirmed:                       # 공간 부족 중 확정된 것이 있으면 완전한지 실제로 읽어 본다
        res, rg = deserialize_into_fresh_slam(orch, d / 'graph', 'pressure_' + level)
        ref_c, meta = pgm_grid_classes(d / 'map.yaml')
        if rg is not None:
            res['agreement'] = agreement(ref_c, float(meta['resolution']), meta['origin'], rg)
        results['restore_pressure_' + level] = res
        check('T8_%s_pressure_confirmed_is_restorable' % level, rg is not None and (res.get('agreement') or {}).get('same_fraction', 0) >= 0.95,
              res)
    json.dump(results, open(OUT / 'metrics_D.json', 'w'), ensure_ascii=False, indent=1, default=str)


# ---------------------------------------------------------------- E
def scen_e(orch):
    entries = orch.confirmed(SRC / 'ckpt')
    stop = [(d, m) for d, m in entries if m['trigger'] == 'ON_STOP'] or entries
    d, m = stop[-1]
    rc, latest = tool('latest', SRC / 'ckpt')
    check('restore_tool_selects_checkpoint', rc == 0 and 'NO_AUTO_RESTORE' in latest.get('restore_policy', ''), latest.get('dir'))
    slam = start_slam()
    cli = orch.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
    orch.until(lambda: cli.service_is_ready(), 30)
    req = DeserializePoseGraph.Request()
    req.filename = str(d / 'graph')
    req.match_type = DeserializePoseGraph.Request.START_AT_FIRST_NODE
    fut = cli.call_async(req)
    orch.until(lambda: fut.done(), 20)
    start_synth()                                             # 정지 상태 합성 센서(drive 명령 없음)
    orch.session = 'isoS2' + 'f' * 27                         # 새 Central 세션
    orch.fake_on = True
    start_gate()
    root = OUT / 'ckpt_after_restore'
    root.mkdir()
    orch.watch(root)
    start_ckpt(root, period=10.0)
    orch.until(lambda: orch.gate and orch.gate.get('map'), 30)
    states = []
    end = time.time() + 40
    while time.time() < end:
        orch.spin(0.25)
        if orch.gate:
            states.append((orch.gate.get('armed'), orch.gate.get('mapping'), orch.gate.get('state'), orch.gate.get('central_session')))
    check('T10_restored_map_published', orch.map is not None and int((orch.map.classes() >= 0).sum()) > 0.5 * m['integrity']['cells']['free'],
          None if orch.map is None else {'known': int((orch.map.classes() >= 0).sum()), 'saved_free': m['integrity']['cells']['free']})
    check('T10_never_armed_and_mapping_idle', bool(states) and all(a is False and mp == 'IDLE' and s == 'IDLE' and c == orch.session
                                                                   for a, mp, s, c in states),
          {'samples': len(states), 'distinct': sorted(set(states), key=str)})
    opens = [v for _, v in orch.edge_ops if 'open' in str(v)]
    check('T10_no_goals_sessions_resume_or_commands', not orch.goal_results and not opens and not [1 for _, v in orch.explore_msgs if v]
          and not orch.cmd_msgs and orch.count_publishers('/central/cmd_vel') == 0 and orch.count_publishers('/cmd_vel') == 0,
          {'goal_results': len(orch.goal_results), 'edge_ops': orch.edge_ops[:3], 'explore': orch.explore_msgs[:3],
           'cmd_msgs': len(orch.cmd_msgs)})
    n = len(orch.gate_events)
    orch.operator(op='mapping', action='resume')
    orch.operator(op='mapping', action='start')
    orch.spin(3)
    rej = [e for _, e in orch.gate_events[n:] if e.get('type') == 'mapping_rejected']
    check('T10_resume_and_start_rejected_without_new_arm', len(rej) >= 2 and orch.gate.get('mapping') == 'IDLE' and not orch.gate.get('armed'),
          rej)
    check('T10_no_armed_event', not [e for _, e in orch.gate_events if e.get('type') == 'armed'], None)


# ----------------------------------------------------------------
def main():
    rclpy.init()
    orch = Orch()
    sampler = Sampler(lambda: orch.ckpt_roots)
    sampler.start()
    code = 0
    try:
        {'A': scen_a, 'B': scen_b, 'C': scen_c, 'D': scen_d, 'E': scen_e}[SCEN](orch)
    except Exception as exc:  # noqa: BLE001 — 시험 도구 실패도 FAIL로 남긴다
        import traceback
        traceback.print_exc()
        check('driver_completed', False, repr(exc))
    finally:
        for proc in list(PROCS.values()):
            proc.stop()
        sampler.close()
        summary = {s: sum(c['status'] == s for c in CHECKS) for s in ('PASS', 'FAIL')}
        json.dump({'scenario': SCEN, 'summary': summary, 'checks': CHECKS, 'source': str(SRC) if SRC else None},
                  open(OUT / 'result.json', 'w'), ensure_ascii=False, indent=1)
        print('ISO', SCEN, summary, flush=True)
        orch.destroy_node()
        rclpy.try_shutdown()
        code = 0 if CHECKS and not summary['FAIL'] else 1
    sys.exit(code)


if __name__ == '__main__':
    main()
