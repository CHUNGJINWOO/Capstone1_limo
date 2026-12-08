#!/usr/bin/env python3
"""현장용 지도 저장·복구 한 번 명령(Central ROS 그래프 안에서 실행). integ/field/central_map.sh가 namespace에 들어가 부른다.

[기능]
  save    --out <새 폴더>                       : 정지 확인 → map_saver(trinary, free 0.196) + slam_toolbox serialize_map →
                                                  저장 전 스캔·자세와 기준 측정(before.json) → 해시(state.json). 'SAVE_OK/SAVE_FAIL' 한 줄.
  restore --save <저장 폴더> --work <새 폴더>     : 저장본 해시 확인 → 사본 → deserialize_map(START_AT_GIVEN_POSE, 저장 전 자세) →
                                                  복구 지도·스캔·자세를 저장 전 기준과 비교. 'RESTORE_PASS/RESTORE_FAIL' 한 줄.
[순서 전제] 복구는 **arm 하기 전**에 한다. 로봇은 저장한 자리에서 움직이지 않았어야 한다(옮겼으면 불통과가 맞다).
  emergency --parent <상위 폴더> [--net-status F] [--checkpoints D] [--reason R]
                                              : **TF·스캔 확인 없이** 지금 SLAM의 지도·pose graph를 UNVERIFIED_EMERGENCY_* 폴더에 보존.
                                                복구·주행에 쓸 수 없다. 'EMERGENCY_SAVED/PARTIAL/FAIL' 한 줄.
  watch    --parent <상위 폴더> --net-status F [--checkpoints D]
                                              : 시계 래치·입력 차단·상태 정지를 감시하다 한 사건에 한 번 emergency 저장(Ctrl-C로 끝).
  classify <폴더>                              : 저장본 등급 확인(ROS 없음). 종료값 0 = 복구 후보.
  snapshot --out <새 파일> [--net-status F]      : 지금의 SLAM 프로세스·/map을 기록(시계 복구 전·후 비교용, 읽기만).
  continuity <before> <after>                   : 두 기록 비교(ROS 없음) 'MAP_CONTINUITY SAME|CHANGED|UNKNOWN'. 종료값 0 = SAME.
[복구 보호(I4)] 게이트가 armed=False·맵핑 IDLE/STOPPED·목표 없음일 때만 불러온다. 비상·불완전·알 수 없는 폴더는 거부한다.
  불러온 뒤에도 같은 조건을 다시 확인한다(그 사이 승인되면 불통과).
[하지 않는 것] 속도·승인·게이트·Agent 토픽을 발행하거나 요청하지 않는다(게이트 상태는 구독만). arm·맵핑 START·주행은 사람이 한다.
  통과는 주행 승인이 아니다. 원본 저장 폴더는 불러오지 않고 읽기만 한다. 기존 폴더를 덮어쓰지 않는다.
[데이터 흐름] /scan_slam(LaserScan), TF map→base_footprint, /slam_toolbox/{serialize,deserialize}_map, map_saver_cli(/map).
[좌표·단위] map 좌표 [m], 방향 [rad](출력에는 deg 병기), 시간 [s].
[주의] slam_toolbox 2.6.10의 deserialize 응답에는 성공 여부가 없다. 그래서 지도와 위치를 직접 확인한다.
종료값: 0 성공, 1 불통과·실패, 2 인자·환경 오류.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import map_preserve_core as pc                                       # noqa: E402
import map_resume_verify_scan as vt                                  # noqa: E402

FILES = pc.FILES
STILL_M, STILL_DEG = 0.02, 1.0                                       # 저장·불러오기 전 정지 판정(2 s 동안)


class Fail(Exception):
    pass


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Session:
    def __init__(self, sim_time: bool):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from tf2_ros import Buffer, TransformListener
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node('map_field_restore', parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()

    def spin_until(self, cond, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return True
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
        return bool(cond())

    def pose(self, timeout: float = 10.0):
        """TF map→base_footprint 최신값 (x [m], y [m], yaw [rad]). 없으면 None."""
        from rclpy.time import Time
        found = []

        def look():
            try:
                t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
            except Exception:                                        # TF가 아직 없거나 끊김
                return False
            q = t.rotation
            found.append((t.translation.x, t.translation.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
            return True
        return found[-1] if self.spin_until(look, timeout) else None

    def still_pose(self):
        a = self.pose()
        self.spin_until(lambda: False, 2.0)
        b = self.pose()
        if a is None or b is None:
            raise Fail('NO_TF_MAP_BASE')
        dyaw = abs(math.degrees(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))))
        if math.hypot(b[0] - a[0], b[1] - a[1]) > STILL_M or dyaw > STILL_DEG:
            raise Fail('ROBOT_OR_POSE_MOVING: 맵핑을 일시정지하고 로봇이 멈춘 뒤 다시 실행')
        return b

    def gate_status(self, timeout: float = 5.0):
        """/d5/gate/status의 최신 내용과 발행자 수. 5 Hz 상태를 2번 이상 새로 받아야 '지금 값'으로 본다."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        got = []
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = self.node.create_subscription(String, '/d5/gate/status', lambda m: got.append(m.data), qos)
        self.spin_until(lambda: len(got) >= 3, timeout)          # 처음 받는 것은 보관값일 수 있다
        publishers = self.node.count_publishers('/d5/gate/status')
        self.node.destroy_subscription(sub)
        if len(got) < 2:
            return None, publishers
        try:
            data = json.loads(got[-1])
        except ValueError:
            return None, publishers
        return data, publishers

    def watch_map(self):
        """SLAM의 /map을 구독해 '알려진 칸이 있는 지도를 본 적이 있는가'를 기록한다."""
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.map_seen = False

        def on_map(m):
            if any(c >= 0 for c in m.data):
                self.map_seen = True
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.node.create_subscription(OccupancyGrid, '/map', on_map, qos)

    def map_once(self, timeout: float = 10.0):
        """SLAM의 최신 /map 한 장(보관값). 없으면 None."""
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        got = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = self.node.create_subscription(OccupancyGrid, '/map', got.append, qos)
        self.spin_until(lambda: bool(got), timeout)
        self.node.destroy_subscription(sub)
        return got[-1] if got else None

    def slam_present(self) -> bool:
        return self.node.count_publishers('/map') > 0

    def serialize_to(self, folder: Path):
        from slam_toolbox.srv import SerializePoseGraph
        req = SerializePoseGraph.Request()
        req.filename = str(folder / 'graph')
        _, resp = self.call(SerializePoseGraph, '/slam_toolbox/serialize_map', req, 90)
        if resp.result != 0:
            raise Fail('SERIALIZE_FAILED result=%s' % resp.result)

    def scan_to(self, path: Path):
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py import message_to_yaml
        from sensor_msgs.msg import LaserScan
        got = []
        sub = self.node.create_subscription(LaserScan, '/scan_slam', got.append, qos_profile_sensor_data)
        self.spin_until(lambda: bool(got), 10)
        self.node.destroy_subscription(sub)
        if not got:
            raise Fail('NO_SCAN_SLAM')
        path.write_text(message_to_yaml(got[-1]) + '---\n')

    def save_raster(self, folder: Path):
        with open(folder / 'map_saver.log', 'w') as log:
            p = subprocess.Popen(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(folder / 'map'), '--free', '0.196',
                                  '--ros-args', '-p', 'map_subscribe_transient_local:=true', '-p', 'save_map_timeout:=10.0'],
                                 stdout=log, stderr=subprocess.STDOUT)
            self.spin_until(lambda: p.poll() is not None, 60)
        if p.poll() is None:
            p.kill()
        if p.poll() != 0 or not (folder / 'map.pgm').is_file():
            raise Fail('MAP_SAVER_FAILED (로그 %s)' % (folder / 'map_saver.log'))

    def call(self, srv_type, name: str, request, timeout: float):
        cli = self.node.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=15.0):
            raise Fail('NO_SERVICE %s' % name)
        fut = cli.call_async(request)
        if not self.spin_until(fut.done, timeout):
            raise Fail('SERVICE_TIMEOUT %s (SLAM 프로세스 확인)' % name)
        return cli, fut.result()


def save(s: Session, out: Path) -> str:
    if out.exists():
        raise Fail('OUT_EXISTS (덮어쓰지 않는다): %s' % out)
    if out.name.startswith(pc.EMERGENCY_PREFIX):
        raise Fail('OUT_NAME_RESERVED (%s*는 비상 저장 전용)' % pc.EMERGENCY_PREFIX)
    try:
        s.still_pose()
    except Fail as exc:
        if 'NO_TF_MAP_BASE' in str(exc):
            raise Fail('%s: TF가 없어 평소 저장을 할 수 없다. Central을 끄지 말고 emergency 명령으로 보존(미검증)한다' % exc) from exc
        raise
    out.mkdir(parents=True)
    try:
        s.save_raster(out)
        s.serialize_to(out)
        if not all((out / f).is_file() and (out / f).stat().st_size > 0 for f in FILES):
            raise Fail('SERIALIZE_FAILED (파일 누락 또는 0바이트)')
        pose = s.still_pose()
        s.scan_to(out / 'scan_before.yaml')
        base = vt.verify(out, out / 'scan_before.yaml', (pose[0], pose[1], math.degrees(pose[2])))
        (out / 'before.json').write_text(json.dumps(base, ensure_ascii=False, indent=1))
        hit = base['scores'].get('hit_fraction', 0.0)
        if hit < vt.MIN_BASE_HIT:
            raise Fail('BASELINE_WEAK hit=%.2f: 저장 전부터 스캔과 지도가 맞지 않는다(파일은 %s에 남김)' % (hit, out))
        (out / 'state.json').write_text(json.dumps({'map_class': pc.CLASS_CANDIDATE, 'pose': pose,
                                                    'sha256': {f: sha(out / f) for f in FILES}}, indent=1))
    except BaseException as exc:
        # 중간에 실패한 폴더가 정상 저장본으로 보이지 않게 표식을 남긴다(파일은 지우지 않는다). Ctrl-C도 같다.
        pc.write_json_new(out / pc.INCOMPLETE_MARKER, {'map_class': pc.CLASS_INCOMPLETE, 'restore_allowed': False,
                                                        'driving_allowed': False, 'reason': str(exc)[:300]})
        raise
    return 'SAVE_OK dir=%s pose x=%.3f y=%.3f yaw=%.1fdeg hit=%.2f class=%s' % (
        out, pose[0], pose[1], math.degrees(pose[2]), hit, pc.CLASS_CANDIDATE)


def emergency(s: Session, parent: Path, reason: str, net_status=None, checkpoints=None, last_good=None):
    """TF·스캔 확인 없이 SLAM 지도·pose graph를 보존한다. 반환: (종료값, 결과 한 줄). 복구·주행에 쓰지 않는다.

    순서: 새 폴더와 EMERGENCY.json(미완료)을 **먼저** 만든다 → 중간에 멈춰도 미검증 표식이 남는다. pose graph를 먼저 받고
    (복구에 필요한 원본), 그다음 지도 그림. 한쪽이 실패해도 다른 쪽은 시도한다. 게이트·net_status·체크포인트는 읽기만."""
    stamp = time.strftime('%m%d_%H%M%S')
    out = parent / (pc.EMERGENCY_PREFIX + stamp)
    n = 1
    while out.exists():
        n += 1
        out = parent / ('%s%s_%d' % (pc.EMERGENCY_PREFIX, stamp, n))
    out.mkdir(parents=True)
    record = pc.read_last_record(net_status) if net_status else None
    meta = pc.emergency_record(reason, record, None, pc.latest_checkpoint(checkpoints), last_good, time.monotonic(),
                               time.strftime('%Y-%m-%dT%H:%M:%S%z'))
    marker = out / pc.EMERGENCY_MARKER
    pc.write_json_new(marker, meta)
    steps = {}
    for name, action in (('posegraph', lambda: s.serialize_to(out)), ('raster', lambda: s.save_raster(out))):
        try:
            action()
            steps[name] = 'OK'
        except Exception as exc:                                     # 다른 한쪽은 계속 시도한다
            steps[name] = '%s: %s' % (type(exc).__name__, exc)
        meta.update(steps=dict(steps), files=pc.file_hashes(out))
        pc.replace_json(marker, meta)
    try:                                                             # 게이트 상태는 없어도 저장은 성립한다
        status, publishers = s.gate_status(3.0)
        full = pc.emergency_record(reason, record, status, None, last_good, time.monotonic(), meta['saved_at']['wall'])
        meta.update(gate_unverified=dict(full['gate_unverified'], publishers=publishers),
                    localization_unverified=full['localization_unverified'])
    except Exception as exc:
        meta['gate_error'] = '%s: %s' % (type(exc).__name__, exc)
    files = pc.file_hashes(out)
    graph_ok = steps.get('posegraph') == 'OK' and pc.required_files_ok(files, ['graph.posegraph', 'graph.data'])
    raster_ok = steps.get('raster') == 'OK' and pc.required_files_ok(files, ['map.pgm', 'map.yaml'])
    meta.update(files=files, complete=bool(graph_ok and raster_ok))
    pc.replace_json(marker, meta)
    tag = 'EMERGENCY_SAVED' if meta['complete'] else 'EMERGENCY_PARTIAL' if (graph_ok or raster_ok) else 'EMERGENCY_FAIL'
    line = '%s dir=%s posegraph=%s raster=%s (TF 미검증: 복구·주행에 쓸 수 없음. Central을 끄기 전에 파일을 확인)' % (
        tag, out, 'OK' if graph_ok else 'FAIL', 'OK' if raster_ok else 'FAIL')
    return (0 if meta['complete'] else 1), line


def watch(s: Session, parent: Path, net_status: Path, checkpoints=None, poll_s: float = 0.5, gone_s: float = 10.0,
          detector=None, max_seconds: float = 0.0, log=print) -> str:
    """net_status를 읽다가 사건마다 한 번 emergency 저장. Central을 끄거나 다시 켜지 않는다. SLAM이 사라지면 끝낸다."""
    detector = detector or pc.IncidentDetector()
    s.watch_map()
    saved, start, gone_since, seen_slam = [], time.monotonic(), None, False
    log('WATCH_START net_status=%s parent=%s' % (net_status, parent))
    while True:
        s.spin_until(lambda: False, poll_s)
        now = time.monotonic()
        if s.slam_present():
            gone_since, seen_slam = None, True
        else:
            gone_since = gone_since if gone_since is not None else now
            if now - gone_since >= gone_s:
                # 한 번도 보지 못했으면 '사라짐'이 아니라 감시가 처음부터 되지 않은 것이다(다른 namespace·SLAM 미기동).
                return 'WATCH_END %s saved=%d %s' % ('SLAM_GONE' if seen_slam else 'SLAM_NOT_SEEN', len(saved), ' '.join(saved))
        why = detector.feed(pc.read_last_record(net_status), now, s.map_seen)
        if why:
            log('WATCH_INCIDENT %s → 비상 저장 시작. Central을 끄지 않는다' % why)
            try:
                _, line = emergency(s, parent, 'watch: ' + why, net_status, checkpoints, detector.last_good)
            except Exception as exc:                                 # 저장 폴더를 못 만드는 등: 감시는 계속하고 사람에게 알린다
                line = 'EMERGENCY_FAIL %s: %s → emergency 명령을 직접 실행(Central은 끄지 않는다)' % (type(exc).__name__, exc)
            log(line)
            saved.append(line.split()[0])
        if max_seconds and now - start >= max_seconds:
            return 'WATCH_END TIME_LIMIT saved=%d %s' % (len(saved), ' '.join(saved))


def snapshot(s: Session, out: Path, net_status=None):
    """반환: (종료값, 한 줄). 지도·SLAM 프로세스를 읽어 새 파일에 남긴다. 못 읽은 항목은 null(나중에 UNKNOWN)."""
    if out.exists():
        raise Fail('OUT_EXISTS (덮어쓰지 않는다): %s' % out)
    msg = s.map_once()
    grid = None
    if msg is not None:
        o, q = msg.info.origin.position, msg.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        grid = pc.grid_record(msg.info.width, msg.info.height, float(msg.info.resolution), (o.x, o.y, yaw), msg.data)
    procs = pc.slam_processes()
    clock = pc.clock_view(pc.read_last_record(net_status)) if net_status else None
    data = {'schema': pc.SNAPSHOT_SCHEMA, 'wall': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'mono': round(time.monotonic(), 3),
            'slam_processes': procs, 'map': grid, 'clock': clock}
    out.parent.mkdir(parents=True, exist_ok=True)
    pc.write_json_new(out, data)
    ok = grid is not None and len(procs) == 1
    return (0 if ok else 1), 'SNAPSHOT_%s file=%s slam_processes=%d map=%s' % (
        'OK' if ok else 'PARTIAL', out, len(procs), 'NONE' if grid is None else 'known=%d' % grid['known'])


def require_gate_idle(s: Session, when: str) -> None:
    status, publishers = s.gate_status()
    problem = pc.restore_gate_problem(status, publishers)
    if problem:
        raise Fail('GATE_NOT_IDLE_%s %s: 웹/CLI에서 맵핑 정지와 disarm을 확인한 뒤 다시 한다' % (when, problem))


def restore(s: Session, src: Path, work: Path, wait_s: float) -> str:
    from geometry_msgs.msg import Pose2D
    from slam_toolbox.srv import DeserializePoseGraph
    grade, why = pc.classify(src)                                    # 비상·불완전·알 수 없는 폴더는 열지 않는다
    if grade != pc.CLASS_CANDIDATE:
        raise Fail('NOT_A_RESTORE_CANDIDATE %s(%s): 이 폴더는 불러오지 않는다' % (grade, why))
    state = json.loads((src / 'state.json').read_text())
    base = json.loads((src / 'before.json').read_text())
    if work.exists():
        raise Fail('WORK_EXISTS (덮어쓰지 않는다): %s' % work)
    for f in FILES:
        if sha(src / f) != state['sha256'][f]:
            raise Fail('SAVED_FILE_HASH_MISMATCH %s: 저장본이 바뀌었다' % f)
    if s.pose(30.0) is None:
        raise Fail('NO_TF_MAP_BASE: 새 Central의 SLAM이 아직 지도를 만들지 않는다(시계·센서 확인)')
    require_gate_idle(s, 'BEFORE')                                   # I4: 승인·맵핑 중에는 지도를 바꾸지 않는다
    copy = work / 'copy'
    copy.mkdir(parents=True)
    for f in FILES:
        shutil.copyfile(src / f, copy / f)
        if sha(copy / f) != state['sha256'][f]:
            raise Fail('COPY_HASH_MISMATCH %s' % f)
    x, y, yaw = state['pose']
    req = DeserializePoseGraph.Request()
    req.filename = str(copy / 'graph')
    req.match_type = DeserializePoseGraph.Request.START_AT_GIVEN_POSE
    req.initial_pose = Pose2D(x=float(x), y=float(y), theta=float(yaw))
    cli, _ = s.call(DeserializePoseGraph, '/slam_toolbox/deserialize_map', req, 90)
    s.spin_until(lambda: False, wait_s)
    if not cli.service_is_ready():
        raise Fail('SLAM_GONE_AFTER_LOAD (graph.data 손상 가능)')
    pose = s.still_pose()
    restored = work / 'restored'
    restored.mkdir()
    s.save_raster(restored)
    s.scan_to(restored / 'scan_after.yaml')
    result = vt.verify(src, restored / 'scan_after.yaml', (pose[0], pose[1], math.degrees(pose[2])), restored, base)
    (work / 'verify.json').write_text(json.dumps(result, ensure_ascii=False, indent=1))
    summary = 'pose_diff=%s hit_drop=%s through_rise=%s map_same=%s' % (
        result['baseline_compare'].get('pose_diff_m'), result['baseline_compare'].get('hit_drop'),
        result['baseline_compare'].get('through_rise'), (result.get('restored_map') or {}).get('same_fraction'))
    if not result['pass']:
        raise Fail('ALIGNMENT_NOT_VERIFIED %s %s' % (summary, result['baseline_compare'].get('reason', '')))
    require_gate_idle(s, 'AFTER')                                    # 복구하는 동안 승인·맵핑이 켜졌으면 불통과
    return 'RESTORE_PASS %s → 화면에서 지도·로봇 위치를 눈으로 확인한 뒤 웹 Arm → 맵핑 START (P1은 현장 승인)' % summary


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim-time', action='store_true', help='시뮬 시계(Gazebo 시험에서만)')
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('save')
    p.add_argument('--out', required=True)
    p = sub.add_parser('restore')
    p.add_argument('--save', required=True)
    p.add_argument('--work', required=True)
    p.add_argument('--wait', type=float, default=12.0)
    for name in ('emergency', 'watch'):
        p = sub.add_parser(name)
        p.add_argument('--parent', required=True)
        p.add_argument('--net-status', required=name == 'watch')
        p.add_argument('--checkpoints')
        if name == 'emergency':
            p.add_argument('--reason', default='manual')
        else:
            p.add_argument('--max-seconds', type=float, default=0.0, help='0 = 끝낼 때까지(시험에서만 제한)')
    p = sub.add_parser('classify')
    p.add_argument('folder')
    p = sub.add_parser('snapshot')
    p.add_argument('--out', required=True)
    p.add_argument('--net-status')
    p = sub.add_parser('continuity')
    p.add_argument('before')
    p.add_argument('after')
    a = ap.parse_args(argv)
    if a.cmd == 'classify':                                          # ROS 없이 파일만 본다
        grade, why = pc.classify(Path(a.folder))
        print('MAP_CLASS %s reason=%s dir=%s' % (grade, why, a.folder), flush=True)
        return 0 if grade == pc.CLASS_CANDIDATE else 1
    if a.cmd == 'continuity':                                        # ROS 없이 두 기록만 비교
        try:
            result = pc.continuity(json.loads(Path(a.before).read_text()), json.loads(Path(a.after).read_text()))
        except (OSError, ValueError) as exc:
            result = {'verdict': 'UNKNOWN', 'items': {}, 'detail': {'error': type(exc).__name__}}
        print('MAP_CONTINUITY %s %s (위치 정합·주행 승인 아님)' % (
            result['verdict'], json.dumps(dict(result['items'], **result['detail']), ensure_ascii=False)), flush=True)
        return 0 if result['verdict'] == 'SAME' else 1
    tag = a.cmd.upper()
    try:
        s = Session(a.sim_time)
    except Exception as exc:                                          # ROS 환경 없음
        print('%s_FAIL ENV %s: %s' % (tag, type(exc).__name__, exc), flush=True)
        return 2
    try:
        opt = lambda v: None if not v else Path(v).resolve()
        if a.cmd == 'save':
            code, line = 0, save(s, Path(a.out).resolve())
        elif a.cmd == 'restore':
            code, line = 0, restore(s, Path(a.save).resolve(strict=True), Path(a.work).resolve(), a.wait)
        elif a.cmd == 'snapshot':
            code, line = snapshot(s, Path(a.out).resolve(), opt(a.net_status))
        elif a.cmd == 'emergency':
            net = opt(a.net_status)
            last_good = None                                         # 수동 실행은 정상 시각을 알 수 없다(null로 남김)
            code, line = emergency(s, Path(a.parent).resolve(), a.reason, net, opt(a.checkpoints), last_good)
        else:
            try:
                line = watch(s, Path(a.parent).resolve(), Path(a.net_status).resolve(), opt(a.checkpoints),
                             max_seconds=a.max_seconds, log=lambda t: print(t, flush=True))
                code = 1 if line.startswith('WATCH_END SLAM_NOT_SEEN') else 0
            except KeyboardInterrupt:
                code, line = 0, 'WATCH_END INTERRUPTED'
        print(line, flush=True)
        return code
    except Exception as exc:                                          # 어떤 실패든 한 줄로 알리고 0이 아닌 값
        print('%s_FAIL %s%s → 중단. arm 하지 않는다' % (tag, '' if isinstance(exc, Fail) else type(exc).__name__ + ': ', exc), flush=True)
        return 1
    finally:
        s.close()


if __name__ == '__main__':
    sys.exit(main())
