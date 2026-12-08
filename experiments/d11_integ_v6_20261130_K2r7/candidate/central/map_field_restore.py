#!/usr/bin/env python3
"""현장용 지도 저장·복구 한 번 명령(Central ROS 그래프 안에서 실행). integ/field/central_map.sh가 namespace에 들어가 부른다.

[기능]
  save    --out <새 폴더>                       : 정지 확인 → map_saver(trinary, free 0.196) + slam_toolbox serialize_map →
                                                  저장 전 스캔·자세와 기준 측정(before.json) → 해시(state.json). 'SAVE_OK/SAVE_FAIL' 한 줄.
  restore --save <저장 폴더> --work <새 폴더>     : 저장본 해시 확인 → 사본 → deserialize_map(START_AT_GIVEN_POSE, 저장 전 자세) →
                                                  복구 지도·스캔·자세를 저장 전 기준과 비교. 'RESTORE_PASS/RESTORE_FAIL' 한 줄.
[순서 전제] 복구는 **arm 하기 전**에 한다. 로봇은 저장한 자리에서 움직이지 않았어야 한다(옮겼으면 불통과가 맞다).
[하지 않는 것] 속도·승인·게이트·Agent 토픽을 발행하거나 요청하지 않는다. arm·맵핑 START·주행은 사람이 웹에서 한다.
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
import map_resume_verify_scan as vt                                  # noqa: E402

FILES = ('map.pgm', 'map.yaml', 'graph.posegraph', 'graph.data')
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
    from slam_toolbox.srv import SerializePoseGraph
    if out.exists():
        raise Fail('OUT_EXISTS (덮어쓰지 않는다): %s' % out)
    s.still_pose()
    out.mkdir(parents=True)
    s.save_raster(out)
    req = SerializePoseGraph.Request()
    req.filename = str(out / 'graph')
    _, resp = s.call(SerializePoseGraph, '/slam_toolbox/serialize_map', req, 90)
    if resp.result != 0 or not all((out / f).is_file() and (out / f).stat().st_size > 0 for f in FILES):
        raise Fail('SERIALIZE_FAILED result=%s' % resp.result)
    pose = s.still_pose()
    s.scan_to(out / 'scan_before.yaml')
    base = vt.verify(out, out / 'scan_before.yaml', (pose[0], pose[1], math.degrees(pose[2])))
    (out / 'before.json').write_text(json.dumps(base, ensure_ascii=False, indent=1))
    hit = base['scores'].get('hit_fraction', 0.0)
    if hit < vt.MIN_BASE_HIT:
        raise Fail('BASELINE_WEAK hit=%.2f: 저장 전부터 스캔과 지도가 맞지 않는다(파일은 %s에 남김)' % (hit, out))
    (out / 'state.json').write_text(json.dumps({'pose': pose, 'sha256': {f: sha(out / f) for f in FILES}}, indent=1))
    return 'SAVE_OK dir=%s pose x=%.3f y=%.3f yaw=%.1fdeg hit=%.2f' % (out, pose[0], pose[1], math.degrees(pose[2]), hit)


def restore(s: Session, src: Path, work: Path, wait_s: float) -> str:
    from geometry_msgs.msg import Pose2D
    from slam_toolbox.srv import DeserializePoseGraph
    state = json.loads((src / 'state.json').read_text())
    base = json.loads((src / 'before.json').read_text())
    if work.exists():
        raise Fail('WORK_EXISTS (덮어쓰지 않는다): %s' % work)
    for f in FILES:
        if sha(src / f) != state['sha256'][f]:
            raise Fail('SAVED_FILE_HASH_MISMATCH %s: 저장본이 바뀌었다' % f)
    if s.pose(30.0) is None:
        raise Fail('NO_TF_MAP_BASE: 새 Central의 SLAM이 아직 지도를 만들지 않는다(시계·센서 확인)')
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
    a = ap.parse_args(argv)
    tag = 'SAVE' if a.cmd == 'save' else 'RESTORE'
    try:
        s = Session(a.sim_time)
    except Exception as exc:                                          # ROS 환경 없음
        print('%s_FAIL ENV %s: %s' % (tag, type(exc).__name__, exc), flush=True)
        return 2
    try:
        line = save(s, Path(a.out).resolve()) if a.cmd == 'save' else \
            restore(s, Path(a.save).resolve(strict=True), Path(a.work).resolve(), a.wait)
        print(line, flush=True)
        return 0
    except Exception as exc:                                          # 어떤 실패든 한 줄로 알리고 0이 아닌 값
        print('%s_FAIL %s%s → 중단. arm 하지 않는다' % (tag, '' if isinstance(exc, Fail) else type(exc).__name__ + ': ', exc), flush=True)
        return 1
    finally:
        s.close()


if __name__ == '__main__':
    sys.exit(main())
