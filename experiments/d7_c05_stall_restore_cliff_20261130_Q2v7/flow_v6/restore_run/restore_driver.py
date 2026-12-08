#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 시뮬 전용: 맵핑 저장 → SLAM 종료 → 복구 → 정합 확인 → Frontier 자동 맵핑 재개의 한 번 확인 드라이버.

사용자 승인: 2026-11-30 "격리 복구 시험을 승인한다" + 정상 동작 경로 1회 확인 지시.
두 시나리오가 서로 다른 Central 그래프에서 돈다(Edge·Gazebo는 유지, 로봇은 그 사이에 움직이지 않는다).
  restore_save  : arm → 맵핑(P1) → 일시정지 → map_saver·serialize_map 저장 → 저장 전 스캔·자세·기준 측정 → 사본 → 정지·disarm
  restore_resume: 새 SLAM → 사본을 deserialize_map(START_AT_GIVEN_POSE, 저장 전 자세) → 지도·자세·스캔 확인(도구 통과가 조건)
                  → arm → 맵핑 START(P1) → 일시정지 → 확장 지도·pose graph 저장 → 기존 칸 보존 비교 → 정지·disarm
좌표: map [m, rad]. 맵핑 시작 때 Gazebo 스폰 = map 원점이므로 참값(gt)과 직접 비교한다. 시간 [s].
안전: 주행 승인·정지는 기존 목표 게이트의 operator 요청만 쓴다. 복구 확인이 불통과면 arm 하지 않고 끝낸다. 원본 저장 폴더는 불러오지 않는다.
"""
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
V6 = HERE.parents[2] / 'd11_integ_v6_20261130_K2r7'
sys.path.insert(0, str(V6 / 'tests' / 'gazebo'))
import driver_gz as dg                                               # noqa: E402  (OUT, SCEN을 argv에서 읽는다)
import rclpy                                                         # noqa: E402
from geometry_msgs.msg import Pose2D                                 # noqa: E402
from rclpy.qos import qos_profile_sensor_data                        # noqa: E402
from rosidl_runtime_py import message_to_yaml                        # noqa: E402
from sensor_msgs.msg import LaserScan                                # noqa: E402
from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph  # noqa: E402

sys.path.insert(0, str(V6 / 'candidate' / 'central'))
sys.path.insert(0, str(HERE.parent / 'restore_field' / 'b' / 'candidate' / 'central'))
import map_checkpoint_core as core                                   # noqa: E402
import map_restore_core as restore                                   # noqa: E402
import map_resume_verify_scan as verify_tool                         # noqa: E402

OUT = Path(dg.OUT)
EXPLORE_S = float(os.environ.get('D5_EXPLORE_S', '60'))
FILES = ('map.pgm', 'map.yaml', 'graph.posegraph', 'graph.data')


def wait_future(d, fut, timeout):
    d.until(lambda: fut.done(), timeout)
    return fut.result() if fut.done() else None


def capture_scan(d, path):
    got = []
    sub = d.create_subscription(LaserScan, '/scan_slam', got.append, qos_profile_sensor_data)
    d.until(lambda: bool(got), 10)
    d.destroy_subscription(sub)
    if got:
        path.write_text(message_to_yaml(got[-1]) + '---\n')
    return bool(got)


def save_raster(d, folder):
    with open(folder / 'map_saver.log', 'w') as log:
        p = subprocess.Popen(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(folder / 'map'), '--free', '0.196',
                              '--ros-args', '-p', 'map_subscribe_transient_local:=true', '-p', 'save_map_timeout:=10.0'],
                             stdout=log, stderr=subprocess.STDOUT)
        d.until(lambda: p.poll() is not None, 60)
    if p.poll() is None:
        p.kill()
    return p.poll() == 0


def serialize(d, folder):
    cli = d.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    if not cli.wait_for_service(timeout_sec=10.0):
        return 'NO_SERVICE'
    req = SerializePoseGraph.Request()
    req.filename = str(folder / 'graph')
    r = wait_future(d, cli.call_async(req), 90)
    return None if r is None else r.result


def pose_now(d):
    d.spin(1.0)
    loc = d.gate.get('localization') or {}
    return loc.get('pose') if loc.get('ok') else None


def err_to_gt(pose, gt):
    if not pose or not gt:
        return None
    dyaw = math.atan2(math.sin(pose[2] - gt[2]), math.cos(pose[2] - gt[2]))
    return {'xy_m': round(math.hypot(pose[0] - gt[0], pose[1] - gt[1]), 3), 'yaw_deg': round(math.degrees(dyaw), 2)}


def checkpoint_status(folder):
    out = {}
    for p in sorted(Path(folder).rglob('STATUS.json')):
        try:
            out = json.loads(p.read_text())
        except (OSError, ValueError):
            pass
    confirmed = sorted(str(p.relative_to(folder)) for p in Path(folder).rglob('ckpt_*') if p.is_dir() and p.name[5:].isdigit())
    return {'confirmed_dirs': confirmed, 'consecutive_failures': out.get('consecutive_failures'),
            'last_confirmed_dir': out.get('last_confirmed_dir')}


def full_save(d, folder, tag):
    folder.mkdir()
    ok_r = save_raster(d, folder)
    code = serialize(d, folder)
    sizes = {f: (folder / f).stat().st_size if (folder / f).is_file() else 0 for f in FILES}
    d.check('%s_map_and_posegraph_saved' % tag, ok_r and code == 0 and all(sizes.values()),
            {'map_saver_ok': ok_r, 'serialize_result': code, 'sizes': sizes})
    return ok_r and code == 0 and all(sizes.values())


def explore(d, tag):
    """arm → 맵핑 START → EXPLORE_S초 탐색 → 일시정지(정지 확인). 반환: 일시정지 성공 여부."""
    if not d.gate['armed']:
        d.arm()
    start_cells, ts = d.known_cells(), time.time()
    seen = set(d.results)
    d.check('%s_mapping_start_running' % tag, d.mapping('start', 'RUNNING', 8), (d.gate['mapping'], d.events[-3:]))
    while time.time() - ts < EXPLORE_S:
        d.spin(5.0)
    new = {k: v[-1] for k, v in d.results.items() if k.startswith('frontier-') and k not in seen}
    counts = {}
    for o, c in new.values():
        counts[o + ':' + c] = counts.get(o + ':' + c, 0) + 1
    d.check('%s_frontier_goal_succeeded' % tag, any(o == 'SUCCEEDED' for o, _ in new.values()), counts)
    grown, dist = d.known_cells() - start_cells, d.travelled(ts)
    d.check('%s_map_grew_while_exploring' % tag, grown > 500 and dist > 0.5,
            {'known_start': start_cells, 'known_end': d.known_cells(), 'gt_distance_m': round(dist, 2),
             'latches': d.gate_latches(ts), 'mapping': d.gate['mapping']})
    if d.gate['mapping'] != 'RUNNING':                    # 중간에 일시정지됐으면 다시 시작한 뒤 일시정지를 확인
        if not d.gate['armed']:
            d.arm(expect=False)
            d.until(lambda: d.gate['armed'], 8)
        d.mapping('start', 'RUNNING', 5)
        d.spin(5.0)
    d.operator(op='mapping', action='pause')
    paused = d.until(lambda: d.gate['mapping'] == 'PAUSED', 25)
    t = time.time()
    d.spin(4.0)
    d.check('%s_paused_and_still' % tag, paused and not d.nonzero(since=t) and d.travelled(t) < 0.02,
            (d.gate['mapping'], len(d.nonzero(since=t)), round(d.travelled(t), 3)))
    return paused


def stop_and_disarm(d, tag):
    d.check('%s_stop_stopped' % tag, d.mapping('stop', 'STOPPED', 20), d.gate['mapping'])
    d.operator(op='disarm')
    d.spin(2.0)
    t = time.time()
    d.spin(3.0)
    d.check('%s_no_motion_after_stop' % tag, not d.nonzero(since=t) and d.travelled(t) < 0.02,
            (len(d.nonzero(since=t)), round(d.travelled(t), 3)))


def scen_save(d):
    d.spin(3.0)
    t = time.time()
    d.spin(2.0)
    d.check('save_no_motion_before_arm', not d.nonzero(since=t), len(d.nonzero(since=t)))
    if not explore(d, 'save'):
        return
    d.spin(6.0)                                           # 일시정지 체크포인트가 끝날 시간
    s1 = OUT / 'save1'
    if not full_save(d, s1, 'save'):
        return
    pose, gt = pose_now(d), d.gt()
    scan_ok = capture_scan(d, s1 / 'scan_before.yaml')
    d.check('save_pose_and_scan_recorded', bool(pose) and scan_ok, {'pose': pose, 'gt': gt, 'pose_error': err_to_gt(pose, gt)})
    ck = checkpoint_status(OUT / 'ckpt1')
    d.check('save_checkpoint_confirmed', bool(ck['confirmed_dirs']), ck)
    if not (pose and scan_ok):
        return
    base = verify_tool.verify(s1, s1 / 'scan_before.yaml', (pose[0], pose[1], math.degrees(pose[2])))
    (s1 / 'before.json').write_text(json.dumps(base, ensure_ascii=False, indent=1))
    d.check('save_baseline_usable', base['scores'].get('hit_fraction', 0) >= verify_tool.MIN_BASE_HIT,
            {'scores': base['scores'], 'absolute': base['alignment']})
    sums = {f: hashlib.sha256((s1 / f).read_bytes()).hexdigest() for f in FILES}
    copy = OUT / 'save1_copy'
    shutil.copytree(s1, copy)
    d.check('save_copy_hashes_match', all(hashlib.sha256((copy / f).read_bytes()).hexdigest() == h for f, h in sums.items()), sums)
    (OUT / 'save1_state.json').write_text(json.dumps({'pose': pose, 'gt': gt, 'sha256': sums}, indent=1))
    stop_and_disarm(d, 'save')


def scen_resume(d):
    state = json.loads((OUT / 'save1_state.json').read_text())
    copy, s1 = OUT / 'save1_copy', OUT / 'save1'
    d.spin(5.0)
    t0 = time.time()
    gt = d.gt()
    moved = math.hypot(gt[0] - state['gt'][0], gt[1] - state['gt'][1])
    d.check('resume_robot_not_moved_since_save', moved < 0.02, {'gt_now': gt, 'gt_saved': state['gt']})
    fresh_cells = d.known_cells()
    cli = d.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
    if not cli.wait_for_service(timeout_sec=20.0):
        d.check('resume_deserialize_called', False, 'NO_SERVICE')
        return
    req = DeserializePoseGraph.Request()
    req.filename = str(copy / 'graph')
    req.match_type = DeserializePoseGraph.Request.START_AT_GIVEN_POSE
    req.initial_pose = Pose2D(x=float(state['pose'][0]), y=float(state['pose'][1]), theta=float(state['pose'][2]))
    resp = wait_future(d, cli.call_async(req), 90)
    d.check('resume_deserialize_called', resp is not None, {'fresh_cells_before': fresh_cells})
    d.spin(12.0)
    pose, gt = pose_now(d), d.gt()
    d.check('resume_slam_alive', cli.service_is_ready(), {'known_cells': d.known_cells(), 'pose': pose})
    r = OUT / 'restored'
    r.mkdir()
    ok_map = save_raster(d, r)
    ok_scan = capture_scan(d, r / 'scan_after.yaml')
    if not (pose and ok_map and ok_scan):
        d.check('resume_alignment_verified', False, {'pose': pose, 'map': ok_map, 'scan': ok_scan})
        return
    base = json.loads((s1 / 'before.json').read_text())
    out = verify_tool.verify(s1, r / 'scan_after.yaml', (pose[0], pose[1], math.degrees(pose[2])), r, base)
    (r / 'verify.json').write_text(json.dumps(out, ensure_ascii=False, indent=1))
    d.check('resume_alignment_verified', out['pass'],
            {'compare': out.get('baseline_compare'), 'restored_map': out.get('restored_map'), 'pose': pose, 'gt': gt,
             'pose_error_to_gt': err_to_gt(pose, gt)})
    d.check('resume_no_motion_before_arm', not d.nonzero(since=t0) and d.travelled(t0) < 0.02,
            (len(d.nonzero(since=t0)), round(d.travelled(t0), 3)))
    d.dump_map('map_restored')
    if not out['pass']:                                   # 정합 확인 불통과: arm 하지 않는다
        return
    if not explore(d, 'resume'):
        return
    d.spin(6.0)
    s2 = OUT / 'save2'
    if full_save(d, s2, 'resume'):
        c1, res1, o1 = core.read_raster(s1)
        c2, res2, o2 = core.read_raster(s2)
        keep = restore.agreement(c1, res1, o1, verify_tool._Raster(c2, res2, o2))
        d.check('resume_expanded_map_keeps_saved_cells',
                int((c2 >= 0).sum()) > int((c1 >= 0).sum()) and keep['occupied_same_fraction'] is not None,
                {'known_saved': int((c1 >= 0).sum()), 'known_expanded': int((c2 >= 0).sum()), 'agreement': keep})
    pose, gt = pose_now(d), d.gt()
    d.check('resume_final_pose_recorded', bool(pose), {'pose': pose, 'gt': gt, 'pose_error_to_gt': err_to_gt(pose, gt)})
    ck = checkpoint_status(OUT / 'ckpt2')
    d.check('resume_checkpoint_confirmed', bool(ck['confirmed_dirs']), ck)
    stop_and_disarm(d, 'resume')


def main():
    rclpy.init()
    d = dg.G()
    try:
        if d.ready(120):
            {'restore_save': scen_save, 'restore_resume': scen_resume}[dg.SCEN](d)
        else:
            d.check('driver_ready', False, 'not ready')
    except Exception as exc:
        import traceback
        traceback.print_exc()
        d.check('driver_completed', False, repr(exc))
    summary = {s: sum(c['status'] == s for c in d.checks) for s in ('PASS', 'FAIL')}
    json.dump({'scenario': dg.SCEN, 'summary': summary, 'checks': d.checks, 'results': d.results},
              open(OUT / ('result_%s.json' % dg.SCEN), 'w'), ensure_ascii=False, indent=1, default=str)
    print('D5_RESTORE', dg.SCEN, summary, flush=True)
    d.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if d.checks and not summary['FAIL'] else 1)


if __name__ == '__main__':
    main()
