#!/usr/bin/env python3
"""[12-01] 같은 실차 기록을 v6h(기존 판정)와 v6s1(후보, 0.8 s 창)의 실제 STALL 노드 코드에 넣어 노트북에서 나란히 비교한다.

rosbag 읽기 전용. ROS 통신 없음(노드의 콜백을 직접 부른다). 실차·모터와 무관하며 어느 쪽 판정도 바꾸지 않는다.

계산하는 것
  [정지 구간 걸림 가정] 기록에서 로봇이 서 있던 구간마다 "이 순간부터 전진 명령·바퀴 0.14 m/s인데 위치는 기록 그대로"라고
      넣고, 5 s 안에 STALL이 래치되는지와 지연을 두 판정에서 같은 시작점으로 잰다. 서 있는 기록은 바퀴가 헛도는
      진동을 담지 않으므로 실제 걸림 시험이 아니다.
  [기록 그대로 재생] 바퀴 odom이 있으면 기록 순서대로 넣어 래치 수를 센다(정상 주행 중 래치 = 오작동 후보).
      /cmd_vel_raw가 기록에 있으면 그 명령을 쓰고, 없으면 바퀴 속도로 가정한 명령을 쓴다(오작동에 불리한 가정, 표시함).

사용: compare_stall.sh <새 결과 폴더> [--assume-stationary] <rosbag 폴더> ...
  --assume-stationary: /odom이 없는 기록(모터 드라이버 없는 nobase)에서, 로봇이 내내 서 있었음을 기록자가 확인한 경우에만.
판정(PASS/FAIL)은 내지 않는다. 합격선은 사용자 결정 사항이다.
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import rclpy

HERE = Path(__file__).resolve().parent
WINDOW_DIR = HERE.parent / 'stall_window_20261201'
sys.path.insert(0, str(WINDOW_DIR))
sys.path.insert(0, str(HERE))
import eval_window as E  # noqa: E402
import replay_nodes as R  # noqa: E402  (기준본·후보 노드 코드와 가짜 시계 Rig)

# 이 도구가 부르는 노드 코드가 두 배포 묶음의 것과 같은지 해시 앞 16자로 확인한다(다르면 실행하지 않는다).
EXPECTED = {'v6h(기존)': (R.BASE, 'c52525a59d8c7a3b', None), 'v6s1(후보 0.8 s)': (R.CAND, '892a8ea26852e058', 0.8)}
GAP = R.GAP                     # 이 간격보다 긴 공백에서 조각을 끊는다(노드의 센서 시한 고장이 나면 STALL이 평가되지 않음)
DRIVE = 0.14                    # 걸림 가정 때의 명령·바퀴 속도[m/s] (D5 상한)
HORIZON_S, LEAD_S, TAIL_S, STEP_S = 5.0, 2.0, 8.0, 2.0


def read_cmd(path):
    """[(수신 시각, vx)] — /cmd_vel_raw. 토픽이 없으면 빈 목록."""
    import rosbag2_py
    from geometry_msgs.msg import Twist
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/cmd_vel_raw']))
    out = []
    while reader.has_next():
        _, raw, t = reader.read_next()
        out.append((t * 1e-9, deserialize_message(raw, Twist).linear.x))
    return out


def contiguous(rows):
    """시각이 GAP 이내로 이어진 조각들."""
    piece = []
    for row in rows:
        if piece and row[0] - piece[-1][0] > GAP:
            yield piece
            piece = []
        piece.append(row)
    if piece:
        yield piece


def stall_cases(still_rows):
    """정지 조각에서 STEP_S 간격의 시작점마다 (앞 LEAD_S는 명령 0, 이어서 TAIL_S는 전진 명령) 입력을 만든다."""
    for piece in contiguous(still_rows):
        start = piece[0][0]
        while start + LEAD_S + TAIL_S <= piece[-1][0] + 1e-6:
            onset = start + LEAD_S
            rows = [r for r in piece if start <= r[0] <= onset + TAIL_S]
            yield [(t, x, y, DRIVE if t >= onset else 0.0, DRIVE if t >= onset else 0.0) for t, x, y in rows], onset
            start += STEP_S


def run_node(module, window, samples):
    rig = R.Rig(module, window)
    try:
        latched, seen = rig.run(samples)
    finally:
        rig.close()
    invalid = 0 not in seen or bool(seen & {module.STATE_FAILSAFE_SENSOR_TIMEOUT, module.STATE_FAILSAFE_ICP_DEGRADED})
    return latched, invalid


def stall_assumption(still_rows):
    delays = {name: [] for name in EXPECTED}
    invalid = 0
    for samples, onset in stall_cases(still_rows):
        got = {}
        for name, (module, _, window) in EXPECTED.items():
            got[name] = run_node(module, window, samples)
        if any(bad for _, bad in got.values()):      # 한쪽이라도 무효면 두 쪽 모두 뺀다(같은 시작점끼리 비교)
            invalid += 1
            continue
        for name, (latched, _) in got.items():
            early = latched is not None and latched < onset
            ok = latched is not None and not early and latched - onset <= HORIZON_S
            delays[name].append(latched - onset if ok else None)
    out = {'cases': len(next(iter(delays.values()))), 'invalid_cases_excluded': invalid}
    for name, values in delays.items():
        hit = np.array([v for v in values if v is not None])
        out[name] = {'not_latched_within_5s': sum(v is None for v in values),
                     'delay_median_s': round(float(np.median(hit)), 2) if hit.size else None,
                     'delay_max_s': round(float(hit.max()), 2) if hit.size else None}
    base, cand = delays.values()
    out['candidate_later_or_missed_where_base_latched'] = sum(
        b is not None and (c is None or c > b + 0.021) for b, c in zip(base, cand))
    return out


def as_recorded(rows, cmd_source):
    """rows: [(t, x, y, cmd, wheel)] — 조각마다 새 노드로 넣고, 래치되면 세고 남은 부분을 새 노드로 이어 간다."""
    out = {'command_source': cmd_source, 'seconds': 0.0, 'pieces': 0}
    for name in EXPECTED:
        out[name] = {'latches': [], 'invalid_pieces': 0}
    for piece in contiguous(rows):
        if len(piece) < 30:
            continue
        out['pieces'] += 1
        out['seconds'] += piece[-1][0] - piece[0][0]
        for name, (module, _, window) in EXPECTED.items():
            rest = piece
            while len(rest) >= 30:
                lead_t, x0, y0 = rest[0][0], rest[0][1], rest[0][2]
                warm = [(lead_t - 2.0 + 0.1 * k, x0, y0, 0.0, 0.0) for k in range(20)]
                latched, invalid = run_node(module, window, warm + rest)
                out[name]['invalid_pieces'] += int(invalid)
                if latched is None:
                    break
                recent = [r for r in rest if latched - 1.5 <= r[0] <= latched]
                out[name]['latches'].append({'t': round(latched, 2),
                                             'wheel_vx_median': round(float(np.median([r[4] for r in recent])), 3) if recent else None})
                rest = [r for r in rest if r[0] > latched]
    out['seconds'] = round(out['seconds'], 1)
    return out


def analyse(path, assume_stationary):
    track, wheel = E.load(path)
    result = {'bag': path, 'lidar_odom_samples': len(track), 'wheel_samples': len(wheel)}
    if len(track) < 100:
        return dict(result, verdict='INCONCLUSIVE', why='LiDAR odom 표본 100개 미만')
    if wheel:
        mask = E.wheel_mask(track, wheel, lambda v, w: abs(v) < 0.005 and abs(w) < 0.01)
        result['stationary_source'] = '/odom'
    elif assume_stationary:
        mask = [True] * len(track)
        result['stationary_source'] = '기록자 지정(--assume-stationary)'
    else:
        return dict(result, verdict='INCONCLUSIVE', why='/odom 없음: 정지 구간을 알 수 없음(--assume-stationary는 기록자가 확인한 경우만)')
    result['stall_assumption'] = stall_assumption([(r[0], r[1], r[2]) for r, still in zip(track, mask) if still])
    if wheel:
        cmd = read_cmd(path)
        wt = np.array([w[0] for w in wheel])
        ct = np.array([c[0] for c in cmd])
        rows = []
        for t, x, y, _ in track:
            k = min(int(np.searchsorted(wt, t)), len(wheel) - 1)
            if abs(wt[k] - t) > 0.3:
                continue
            v = wheel[k][1]
            if cmd:
                j = int(np.searchsorted(ct, t, side='right')) - 1
                c = cmd[j][1] if j >= 0 and t - ct[j] <= 0.3 else 0.0
            else:
                c = max(abs(v), 0.08) if abs(v) >= 0.02 else 0.0
            rows.append((t, x, y, abs(c), v))
        result['as_recorded'] = as_recorded(rows, '/cmd_vel_raw 기록' if cmd else '바퀴 속도로 가정(오작동에 불리)')
    if not result['stall_assumption']['cases'] and not result.get('as_recorded', {}).get('pieces'):
        return dict(result, verdict='INCONCLUSIVE', why='비교할 구간 없음(정지 10 s 이상 연속 구간·주행 조각 모두 없음)')
    return dict(result, verdict='MEASURED')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True, help='새 결과 JSON 파일(있으면 거부)')
    ap.add_argument('--assume-stationary', action='store_true')
    ap.add_argument('bags', nargs='+')
    a = ap.parse_args()
    nodes = {}
    for name, (module, expected, window) in EXPECTED.items():
        digest = hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()[:16]
        if digest != expected:
            print('NODE_HASH_MISMATCH %s %s != %s — 비교하지 않는다' % (name, digest, expected), file=sys.stderr)
            return 4
        nodes[name] = {'node_sha256_16': digest, 'lidar_vel_window_sec': window or 0.0}
    rclpy.init()
    results = []
    for path in a.bags:
        try:
            results.append(analyse(path, a.assume_stationary))
        except RuntimeError as exc:
            results.append({'bag': path, 'verdict': 'INCONCLUSIVE', 'why': 'OPEN_FAILED ' + str(exc)[:80]})
        print(json.dumps(results[-1], ensure_ascii=False), flush=True)
    rclpy.shutdown()
    with open(a.out, 'x') as f:
        json.dump({'nodes': nodes, 'limits': '정지 기록의 걸림 가정은 실제 걸림이 아니다. 합격선 없음.', 'results': results},
                  f, ensure_ascii=False, indent=1)
    return 0 if all(r['verdict'] == 'MEASURED' for r in results) else 3


if __name__ == '__main__':
    sys.exit(main())
