#!/usr/bin/env python3
"""A/B 실행 1회의 지표 계산(읽기만). 기준은 docs/AB_PLAN_NAV_20261130.md에서 실행 전에 확정했다.

접촉: /limo/contacts(물리 엔진이 보고한 접촉, 직접 측정) — 지면과의 접촉은 양성 대조로만 쓰고 장애물 접촉에서 뺀다.
      지면 접촉조차 없으면 접촉 0이 아니라 UNCERTAIN(센서가 동작했다는 근거가 없음).
최소 거리: 참값 자세 + SDF 충돌 형상의 평면 거리(추정, world_geom.py).
STALL: /stall_detector/status_json의 상태 전이. 탐색 면적: /map의 알려진 칸. 목표 결과: launch.log 문구 수.
단위: 시간 s(시뮬), 거리 m, 면적 m².
사용: ab_metrics.py <실행 폴더> <저장소 루트> <출력 json>   (ROS Humble source 뒤 — 메시지 해석용 import만, 노드 없음)
"""
import bisect
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'analysis'))
from world_geom import distance, model_shapes, world_shapes  # noqa: E402

REQUIRED = ('/clock', '/ground_truth/world_odom', '/map', '/stall_detector/status_json', '/cmd_vel')
EPISODE_GAP_S = 0.5
WINDOW_S = 120.0                    # 비교용 평가 창(bag 첫 /clock부터, sim s)
GROUND_GAP_MAX_S = 1.0              # 바퀴별 지면 접촉(양성 대조)의 최대 허용 공백(sim s)
WHEELS = ('fl_wheel_collision', 'fr_wheel_collision', 'rl_wheel_collision', 'rr_wheel_collision')
GROUND_WORDS = ('ground_plane',)
LOG_COUNTS = {'goal_reached': 'Reached the goal', 'progress_failed': 'Failed to make progress',
              'plan_failed': 'failed to create plan', 'collision_ahead': 'Collision Ahead', 'stall_latched_log': '[STALL LATCHED]',
              'explore_stopped': 'Exploration stopped', 'process_died': 'process has died'}


def contact_episodes(samples, gap=EPISODE_GAP_S):
    """[(t, 로봇 충돌명, 상대 충돌명)] → 지면을 뺀 접촉 사건 목록과 지면 접촉 메시지 수. 상대 형상별로 끊김 > gap이면 새 사건."""
    ground = 0
    last, episodes = {}, []
    for t, a, b in sorted(samples):
        robot, other = (a, b) if a.startswith('limo::') else (b, a)
        if not robot.startswith('limo::') or other.startswith('limo::'):
            continue
        if any(w in other for w in GROUND_WORDS):
            ground += 1
            continue
        i = last.get(other)
        if i is None or t - episodes[i]['end'] > gap:
            last[other] = len(episodes)
            episodes.append({'start': round(t, 3), 'end': t, 'other': other, 'robot_parts': {robot.split('::')[-1]}, 'samples': 1})
        else:
            e = episodes[i]
            e['end'] = t
            e['robot_parts'].add(robot.split('::')[-1])
            e['samples'] += 1
    for e in episodes:
        e['end'] = round(e['end'], 3)
        e['robot_parts'] = sorted(e['robot_parts'])
    return episodes, ground


def ground_liveness(samples, t0, t1, gap_max=GROUND_GAP_MAX_S):
    """바퀴마다 [t0, t1] 안의 지면 접촉 최대 공백(창 시작·끝 포함). 모두 gap_max 이하면 센서가 창 전체에서 살아 있었다고 본다."""
    times = {w: [] for w in WHEELS}
    for t, a, b in samples:
        robot, other = (a, b) if a.startswith('limo::') else (b, a)
        part = robot.split('::')[-1]
        if part in times and any(g in other for g in GROUND_WORDS) and t0 <= t <= t1:
            times[part].append(t)
    gaps = {}
    for wheel, ts in times.items():
        edges = [t0] + sorted(ts) + [t1]
        gaps[wheel] = round(max(b - a for a, b in zip(edges, edges[1:])), 3) if ts else None
    return {'max_gap_s': gaps, 'alive': all(g is not None and g <= gap_max for g in gaps.values())}


def window_metrics(data, t0):
    """평가 창 [t0, t0+WINDOW_S]의 접촉·STALL·면적. 창을 채우지 못하면 complete False."""
    t1 = t0 + WINDOW_S
    complete = bool(data['clock']) and data['clock'][-1][1] >= t1
    live = ground_liveness(data['contacts'], t0, t1)
    episodes, _ = contact_episodes([s for s in data['contacts'] if t0 <= s[0] <= t1])
    stall = stall_summary([(t, s) for t, s in data['stall'] if t0 <= t <= t1])
    area = [a for t, a in data['map'] if t <= t1]
    return {'window_s': [round(t0, 2), round(t1, 2)], 'complete': complete,
            'contact': {'status': 'MEASURED' if complete and live['alive'] else 'UNCERTAIN',
                        'episodes': len(episodes) if complete and live['alive'] else None,
                        'episodes_seen': len(episodes), 'first': episodes[0] if episodes else None, 'ground_liveness': live},
            'stall': stall, 'area_m2_at_end_of_window': round(area[-1], 2) if complete and area else None}


def stall_summary(states):
    """[(t, state)] → 래치·대기 진입 횟수와 첫 래치 시각."""
    latches, pendings, first, prev = 0, 0, None, None
    counts = {}
    for t, s in states:
        counts[s] = counts.get(s, 0) + 1
        if s != prev:
            if s == 'STALL_LATCHED':
                latches += 1
                first = round(t, 2) if first is None else first
            elif s == 'STALL_PENDING':
                pendings += 1
        prev = s
    return {'latch_entries': latches, 'first_latch_sim_s': first, 'pending_entries': pendings, 'state_samples': counts}


def known_area(msg):
    return sum(1 for v in msg.data if v >= 0) * msg.info.resolution ** 2


def read_run(run: Path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run / 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {'/clock', '/ground_truth/world_odom', '/map', '/stall_detector/status_json', '/limo/contacts', '/plan'}
    data = {'counts': {}, 'clock': [], 'pose': [], 'map': [], 'stall': [], 'contacts': [], 'plan': 0}
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        data['counts'][topic] = data['counts'].get(topic, 0) + 1
        if topic not in wanted:
            continue
        m = deserialize_message(raw, get_message(types[topic]))
        if topic == '/clock':
            data['clock'].append((ts * 1e-9, m.clock.sec + m.clock.nanosec * 1e-9))
            continue
        sim = data['clock'][-1][1] if data['clock'] else 0.0
        if topic == '/ground_truth/world_odom':
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            data['pose'].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw))
        elif topic == '/map':
            data['map'].append((sim, known_area(m)))
        elif topic == '/stall_detector/status_json':
            d = json.loads(m.data)
            data['stall'].append((float(d.get('sim_time', sim)), d.get('state')))
        elif topic == '/limo/contacts':
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            for c in m.contacts:
                data['contacts'].append((t or sim, c.collision1.name, c.collision2.name))
        else:
            data['plan'] += 1
    return data


def clearance(pose, repo: Path, rate_s=0.1):
    """참값 자세 시계열의 최소 로봇-장애물 거리(추정). 지면 제외, 높이가 겹치는 쌍만."""
    import xml.etree.ElementTree as ET
    pkg = repo / 'capstone_ws/src/limo_capstone'
    model = ET.parse(pkg / 'models/limo_eval_diff/model.sdf').getroot().find('model')
    world = [w for w in world_shapes(pkg) if not w[0].startswith(GROUND_WORDS)]
    centers = [(sum(x for x, _ in p) / len(p), sum(y for _, y in p) / len(p),
                max(math.hypot(x - sum(a for a, _ in p) / len(p), y - sum(b for _, b in p) / len(p)) for x, y in p))
               for _, p, _, _ in world]
    best, series, last_t = (9.9, None, None), [], -1e9
    for t, x, y, yaw in pose:
        if t - last_t < rate_s:
            continue
        last_t = t
        robot = model_shapes([x, y, 0.045, 0, 0, yaw], model, 'robot')
        d_min, who = 9.9, None
        for (name, poly, z0, z1), (cx, cy, r) in zip(world, centers):
            if math.hypot(cx - x, cy - y) - r > 0.25 + min(d_min, 0.5):
                continue
            for _, rp, rz0, rz1 in robot:
                if min(rz1, z1) - max(rz0, z0) > 0:
                    d = distance(rp, poly)
                    if d < d_min:
                        d_min, who = d, name
        series.append((t, d_min))
        if d_min < best[0]:
            best = (d_min, round(t, 2), who)
    return {'min_clearance_m': round(best[0], 4), 'at_sim_s': best[1], 'nearest': best[2],
            'samples_below_5mm': sum(1 for _, d in series if d < 0.005), 'samples': len(series)}


def metrics(run: Path, repo: Path):
    out = {'run': run.name, 'valid': True, 'invalid_reasons': []}
    log = (run / 'launch.log').read_text(errors='replace') if (run / 'launch.log').exists() else ''
    res = (run / 'result.txt').read_text(errors='replace') if (run / 'result.txt').exists() else ''
    out['run_finished'] = 'run_finished' in res
    params_file = run / 'controller_params.yaml'
    out['controller_params_recorded'] = params_file.exists() and params_file.stat().st_size > 0
    out['log_counts'] = {k: log.count(v) for k, v in LOG_COUNTS.items()}
    died = run / 'died_before_sigint.txt'
    out['died_before_stop'] = died.read_text().splitlines() if died.exists() else None
    try:
        data = read_run(run)
    except Exception as exc:  # noqa: BLE001 — 읽지 못한 실행은 '유효하지 않음'으로 남긴다
        out.update(valid=False, invalid_reasons=['BAG_UNREADABLE: %s' % exc])
        return out
    out['topic_counts'] = data['counts']
    missing = [t for t in REQUIRED if not data['counts'].get(t)]
    if missing:
        out['valid'] = False
        out['invalid_reasons'].append('MISSING_TOPICS: %s' % ','.join(missing))
    if data['clock']:
        out['window'] = window_metrics(data, data['clock'][0][1])
        wall = data['clock'][-1][0] - data['clock'][0][0]
        sim = data['clock'][-1][1] - data['clock'][0][1]
        out['rtf'] = round(sim / wall, 3) if wall > 0 else None
        out['sim_span_s'] = [round(data['clock'][0][1], 2), round(data['clock'][-1][1], 2)]
    episodes, ground = contact_episodes(data['contacts'])
    out['contact'] = {'status': 'MEASURED' if ground else 'UNCERTAIN_NO_GROUND_CONTACT_SEEN', 'ground_contact_samples': ground,
                      'episodes': len(episodes) if ground else None, 'first': episodes[0] if episodes else None,
                      'all': episodes[:50]}
    out['stall'] = stall_summary(data['stall'])
    if data['map']:
        t0 = data['clock'][0][1]
        times = [t for t, _ in data['map']]
        at = lambda s: round(data['map'][max(bisect.bisect(times, t0 + s) - 1, 0)][1], 2)
        out['map'] = {'messages': len(data['map']), 'area_60s': at(60), 'area_120s': at(120), 'area_end': round(data['map'][-1][1], 2)}
    if data['pose']:
        path, ref = 0.0, None
        for _, x, y, _ in data['pose']:
            if ref is None or math.hypot(x - ref[0], y - ref[1]) >= 0.02:
                path += 0.0 if ref is None else math.hypot(x - ref[0], y - ref[1])
                ref = (x, y)
        out['truth_path_m'] = round(path, 3)
        out['clearance'] = clearance(data['pose'], repo)
    out['plan_messages'] = data['plan']
    return out


if __name__ == '__main__':
    result = metrics(Path(sys.argv[1]), Path(sys.argv[2]))
    Path(sys.argv[3]).write_text(json.dumps(result, ensure_ascii=False, indent=1))
    print(json.dumps({k: result.get(k) for k in ('run', 'valid', 'rtf', 'truth_path_m')}, ensure_ascii=False))
