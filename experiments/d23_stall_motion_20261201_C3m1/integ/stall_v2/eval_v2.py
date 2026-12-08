"""[v6s2 평가] PLAN.md의 1~5. 실제 노드 코드에 가짜 시계로 입력을 넣는다(rosbag 읽기 전용, ROS 통신·모터 없음). 값은 PLAN에 고정.

사용(전용 netns, ROS source): python3 -s -B eval_v2.py --part 1|2|3|4 [--assume <bag>...] [--bags <bag>...]
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np
import rclpy

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / 'integ/tests_v6s2'))
import rig as R  # noqa: E402

NEW = R.module(R.NEW, 'stall_new')
BASE = R.module(R.BASE, 'stall_base')
W = dict(lidar_vel_window_sec=0.8)
D = dict(stall_displacement_window_sec=1.5)
VARIANTS = (('V0 기존', BASE, {}), ('V1 창0.8', NEW, W), ('V2 순이동', NEW, D), ('V3 창+순이동', NEW, {**W, **D}),
            ('V4 V3+회전', NEW, {**W, **D, 'stall_rotation_ratio': 0.3}))
GAP, DRIVE = 0.35, 0.14


def read_bag(path):
    import rosbag2_py
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    types = {'/odometry/lidar_odom': Odometry, '/odom': Odometry, '/imu': Imu, '/cmd_vel': Twist}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    out = {k: [] for k in types}
    while reader.has_next():
        topic, raw, received = reader.read_next()
        m = deserialize_message(raw, types[topic])
        if topic == '/cmd_vel':                      # 헤더가 없어 기록 수신 시각을 쓴다
            out[topic].append((received * 1e-9, m.linear.x, m.angular.z))
            continue
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if topic == '/odometry/lidar_odom':
            out[topic].append((t, m.pose.pose.position.x, m.pose.pose.position.y))
        elif topic == '/odom':
            out[topic].append((t, m.twist.twist.linear.x, m.twist.twist.angular.z))
        else:
            out[topic].append((t, m.angular_velocity.z))
    for v in out.values():
        v.sort()
    return out


def events(data):
    """시각순 이벤트 → rig 입력 줄. 명령은 마지막 값을 0.25 s까지 유지한다(노드의 입력 시한과 같다)."""
    ev = sorted([(r[0], 0, r) for r in data['/odometry/lidar_odom']] + [(r[0], 1, r) for r in data['/odom']] +
                [(r[0], 2, r) for r in data['/imu']] + [(r[0], 3, r) for r in data['/cmd_vel']], key=lambda e: e[:2])
    cmd, rows = (-1e9, 0.0, 0.0), []
    for t, kind, r in ev:
        if kind == 3:
            cmd = r
        fresh = t - cmd[0] <= 0.25
        row = dict(t=t, x=None, y=None, cmd=cmd[1] if fresh else 0.0, cwz=cmd[2] if fresh else 0.0, wheel=None, wwz=0.0, gz=None)
        if kind == 0:
            row.update(x=r[1], y=r[2])
        elif kind == 1:
            row.update(wheel=r[1], wwz=r[2])
        elif kind == 2:
            row.update(gz=r[1])
        rows.append(row)
    return rows


def warm_rows(t0, x, y, imu, seconds=2.0):
    out = []
    for k in range(int(seconds * 50)):
        t = t0 - seconds + 0.02 * k
        out.append(dict(t=t, x=x if k % 5 == 0 else None, y=y, cmd=0.0, cwz=0.0, wheel=0.0, wwz=0.0, gz=0.0 if imu else None))
    return out


def run(mod, params, rows):
    g = R.Rig(mod, **params)
    try:
        latched, seen, _ = g.run(rows)
        cause = getattr(g.node, 'stall_cause', None)
    finally:
        g.close()
    bad = 0 not in seen or bool(seen & {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED})
    return latched, cause, bad


def contiguous_lidar(data, mask):
    """mask(t)가 참인 LiDAR 표본의 연속 구간."""
    piece = []
    for r in data['/odometry/lidar_odom']:
        if mask(r[0]) and (not piece or r[0] - piece[-1][0] <= GAP):
            piece.append(r)
        else:
            if len(piece) > 1:
                yield piece[0][0], piece[-1][0]
            piece = [r] if mask(r[0]) else []
    if len(piece) > 1:
        yield piece[0][0], piece[-1][0]


def nearest(series, t, age):
    if not series:
        return None
    k = min(int(np.searchsorted([s[0] for s in series], t)), len(series) - 1)
    return series[k] if abs(series[k][0] - t) <= age else None


def part1(assume, bags):
    """실차 정지 구간 + 전진 가정: 2 s마다 시작, 5 s 안 미감지와 지연."""
    delays = {name: [] for name, _, _ in VARIANTS[:4]}
    invalid = 0
    for path, assumed in [(p, True) for p in assume] + [(p, False) for p in bags]:
        data = read_bag(path)
        if len(data['/odometry/lidar_odom']) < 100:
            print('  SKIP', path)
            continue
        wt = [w[0] for w in data['/odom']]

        def still(t):
            if assumed:
                return True
            if not wt:
                return False
            k = min(int(np.searchsorted(wt, t)), len(wt) - 1)
            w = data['/odom'][k]
            return abs(w[0] - t) <= 0.3 and abs(w[1]) < 0.005 and abs(w[2]) < 0.01
        n0 = len(delays['V0 기존'])
        for a, b in contiguous_lidar(data, still):
            start = a
            while start + 10.0 <= b:
                onset = start + 2.0
                part = [r for r in data['/odometry/lidar_odom'] if start <= r[0] <= start + 10.0]
                rows = []
                k = 0
                while start + 0.02 * k <= part[-1][0]:                     # 바퀴·명령은 50 Hz로 가정
                    t = start + 0.02 * k
                    on = t >= onset
                    rows.append(dict(t=t, x=None, y=None, cmd=DRIVE if on else 0.0, cwz=0.0, wheel=DRIVE if on else 0.0, wwz=0.0, gz=None))
                    k += 1
                rows += [dict(t=r[0], x=r[1], y=r[2], cmd=DRIVE if r[0] >= onset else 0.0, cwz=0.0, wheel=None, wwz=0.0, gz=None) for r in part]
                rows.sort(key=lambda r: r['t'])
                got = {name: run(mod, p, rows) for name, mod, p in VARIANTS[:4]}
                if any(v[2] for v in got.values()):
                    invalid += 1
                else:
                    for name, (latched, _, _) in got.items():
                        ok = latched is not None and onset <= latched <= onset + 5.0
                        delays[name].append(latched - onset if ok else None)
                start += 2.0
        print('  %-60s 사례 %d' % (path[-60:], len(delays['V0 기존']) - n0), flush=True)
    n = len(delays['V0 기존'])
    print('[1] 정지 기록+전진 가정: 사례 %d, 무효 제외 %d' % (n, invalid))
    base = delays['V0 기존']
    for name, d in delays.items():
        hit = np.array([x for x in d if x is not None])
        later = sum(b is not None and (c is None or c > b + 0.021) for b, c in zip(base, d))
        print('  %-12s 5 s 미감지 %5.1f%% | 지연 p50/p95/최대 %s | V0보다 늦거나 놓침 %d' % (
            name, 100 * (1 - len(hit) / max(n, 1)), '%.2f/%.2f/%.2f' % (np.median(hit), np.percentile(hit, 95), hit.max()) if hit.size else '-', later))


def part2(bags):
    """실차 주행 기록 그대로(/cmd_vel 최종 명령): 래치 수(오작동 후보)."""
    total = {name: [0, 0.0, [], 0] for name, _, _ in VARIANTS}      # 래치, 명령 시간[s], 상세, 무효 조각
    for path in bags:
        data = read_bag(path)
        if not data['/cmd_vel'] or len(data['/odometry/lidar_odom']) < 100:
            print('  SKIP(명령 또는 LiDAR odom 없음)', path)
            continue
        rows = events(data)
        ts = np.array([r['t'] for r in rows])
        pieces = list(contiguous_lidar(data, lambda t: True))
        per = {name: 0 for name, _, _ in VARIANTS}
        driving = 0.0
        for a, b in pieces:
            if b - a < 3.0:
                continue
            seg = rows[int(np.searchsorted(ts, a)):int(np.searchsorted(ts, b))]
            moving = [r for r in data['/cmd_vel'] if a <= r[0] <= b]
            cmd_s = sum(min(n[0] - m[0], 0.25) for m, n in zip(moving, moving[1:]) if m[1] >= 0.075 or abs(m[2]) >= 0.2)
            driving += cmd_s
            lidar0 = next(r for r in data['/odometry/lidar_odom'] if r[0] >= a)
            for name, mod, params in VARIANTS:
                rest = seg
                while rest and rest[-1]['t'] - rest[0]['t'] >= 3.0:
                    warm = warm_rows(rest[0]['t'], lidar0[1], lidar0[2], bool(data['/imu']))
                    near = nearest(data['/odometry/lidar_odom'], rest[0]['t'], 0.5)
                    if near:
                        warm = warm_rows(rest[0]['t'], near[1], near[2], bool(data['/imu']))
                    latched, cause, bad = run(mod, params, warm + rest)
                    total[name][3] += int(bad)
                    if latched is None:
                        break
                    recent = [r for r in rest if latched - 1.5 <= r['t'] <= latched]
                    wheel = [r['wheel'] for r in recent if r['wheel'] is not None]
                    gz = [r['gz'] for r in recent if r['gz'] is not None]
                    pos = [(r['x'], r['y']) for r in recent if r['x'] is not None]
                    total[name][2].append('%s t=%.1f %s cmd=%.2f/%.2f wheel=%.2f gz=%.2f lidar_disp=%.3f' % (
                        path.split('/')[-2][-22:], latched - data['/odometry/lidar_odom'][0][0], cause or 'forward_speed',
                        np.median([r['cmd'] for r in recent]), np.median([r['cwz'] for r in recent]),
                        np.median(wheel) if wheel else math.nan, np.mean(gz) if gz else math.nan,
                        math.dist(pos[0], pos[-1]) if len(pos) > 1 else math.nan))
                    per[name] += 1
                    total[name][0] += 1
                    rest = [r for r in rest if r['t'] > latched + 3.0]
        for name in total:
            total[name][1] += driving
        print('  %-40s 명령 %.0f s | 래치 %s' % (path[-40:], driving, ' '.join('%s=%d' % (k.split()[0], v) for k, v in per.items())), flush=True)
    print('[2] 실차 주행 재생')
    for name, (latches, seconds, detail, bad) in total.items():
        print('  %-12s 래치 %d / 명령 %.0f s (분당 %.2f) | 센서 시한 포함 구간 %d' % (name, latches, seconds, 60 * latches / max(seconds, 1e-9), bad))
    for name, (_, _, detail, _) in total.items():
        for line in detail[:40]:
            print('    %s | %s' % (name.split()[0], line))


def part3(bags):
    """실차 회전 구간의 명령·바퀴는 그대로, LiDAR 위치는 고정, 자이로는 같은 기록의 정지 자이로로 바꾼 걸림 모사."""
    cases = []
    pool = []
    for path in bags:
        data = read_bag(path)
        if not (data['/imu'] and data['/cmd_vel'] and data['/odom'] and data['/odometry/lidar_odom']):
            continue
        wt = [w[0] for w in data['/odom']]
        for t, g in data['/imu'][::5]:
            k = min(int(np.searchsorted(wt, t)), len(wt) - 1)
            if abs(data['/odom'][k][1]) < 0.005 and abs(data['/odom'][k][2]) < 0.01:
                pool.append(g)
        rows = events(data)
        start = None
        sign = 0
        for r in rows:
            s = 0 if abs(r['cwz']) < 0.2 else (1 if r['cwz'] > 0 else -1)
            if s != sign:
                if sign and start is not None and r['t'] - start >= 2.5:
                    cases.append((path, start, min(r['t'], start + 6.0), rows, data))
                start, sign = r['t'], s
    gpool = np.array(pool)
    print('[3] 회전 걸림 모사: 실차 회전 명령 구간 %d개(2.5 s 이상 같은 부호), 정지 자이로 표본 %d (평균 %.4f, p99 |g| %.3f)' % (
        len(cases), gpool.size, gpool.mean(), np.percentile(np.abs(gpool), 99)))
    rng = np.random.default_rng(3)
    delays = {name: [] for name, _, _ in (VARIANTS[0], VARIANTS[4])}
    for path, a, b, rows, data in cases:
        seg = [dict(r) for r in rows if a <= r['t'] <= b]
        near = nearest(data['/odometry/lidar_odom'], a, 0.5)
        if not near or not seg:
            continue
        for r in seg:
            if r['gz'] is not None:
                r['gz'] = float(gpool[rng.integers(gpool.size)])
            if r['x'] is not None:
                r['x'], r['y'] = near[1] + rng.normal(0, 0.003), near[2] + rng.normal(0, 0.003)
        for name, mod, params in (VARIANTS[0], VARIANTS[4]):
            latched, cause, _ = run(mod, params, warm_rows(a, near[1], near[2], True) + seg)
            delays[name].append(None if latched is None else latched - a)
    for name, d in delays.items():
        hit = np.array([x for x in d if x is not None])
        long_cases = [x for x, c in zip(d, cases) if c[2] - c[1] >= 2.5]
        print('  %-12s 모사 %d | 미감지 %d | 지연 p50/최대 %s' % (name, len(d), sum(x is None for x in long_cases),
              '%.2f/%.2f' % (np.median(hit), hit.max()) if hit.size else '-'))


def part4():
    """합성: 배포 판 점-점 추정기 출력(특징 부족 환경의 정상 이동 오작동)과 위치 잡음 걸림."""
    exp = ROOT.parent
    sys.argv = ['synthetic', str(exp / 'd15_field_run_20261130_H1m7/integ/stall_window_20261201'),
                str(exp / 'd11_integ_v6_20261130_K2r7/tests/estimator'),
                str(exp / 'overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone')]
    syn = R.module(exp / 'd21_stall_window_20261201_S4k8/integ/stall_eval_20261201/synthetic.py', 'syn')

    def to_rows(source):
        out = [dict(t=100.0 + k * 0.1, x=source[0][1], y=source[0][2], cmd=0.0, cwz=0.0, wheel=0.0, wwz=0.0, gz=0.0) for k in range(20)]
        for s in source:
            for j in range(5):                                          # 명령·바퀴·자이로 50 Hz
                t = s[0] + 0.02 * j
                out.append(dict(t=t, x=s[1] if j == 0 else None, y=s[2], cmd=s[3], cwz=s[5] if len(s) > 5 else 0.0, wheel=s[4], wwz=0.0, gz=None))
        return out
    print('[4-a 특징 환경 × 동작, 정상 이동] 래치 수(3 seed × 거리 잡음 2) | ' + ' '.join(v[0] for v in VARIANTS[:4]))
    total = np.zeros(4, int)
    n = 0
    by_env = {}
    for env in syn.ENVS:
        segs = syn.C.world(env)
        for kind, v in (('straight', 0.08), ('straight', 0.10), ('straight', 0.14), ('arc', 0.10), ('pause', 0.10)):
            for noise in (0.005, 0.015):
                for seed in (1, 2, 3):
                    est, _ = syn.estimate(segs, syn.script(kind, v), noise, seed)
                    rows = to_rows([(r[0], r[1], r[2], r[3], r[4]) for r in est])
                    hit = np.array([run(mod, p, rows)[0] is not None for _, mod, p in VARIANTS[:4]], int)
                    total += hit
                    by_env.setdefault(env, np.zeros(4, int))
                    by_env[env] += hit
                    n += 1
        print('  %-9s %s (30회 중)' % (env, ' '.join('%3d' % x for x in by_env[env])), flush=True)
    print('  합계 %d회: %s' % (n, ' '.join('%s=%d' % (v[0].split()[0], x) for v, x in zip(VARIANTS[:4], total))))
    print('[4-b 걸림: 이동 2 s 뒤 위치 고정 + 잡음, 명령·바퀴 0.10] σ[mm] | 5 s 미감지(200회) ' + ' '.join(v[0].split()[0] for v in VARIANTS[:4]))
    for sigma in (0.0, 0.002, 0.004, 0.008, 0.012):
        rng = np.random.default_rng(int(sigma * 1e4) + 1)
        miss = np.zeros(4, int)
        lat = [[] for _ in range(4)]
        for _ in range(200):
            src = [(102.0 + k * 0.1, 0.01 * k + rng.normal(0, sigma), rng.normal(0, sigma), 0.10, 0.10) for k in range(20)]
            src += [(104.0 + k * 0.1, 0.19 + rng.normal(0, sigma), rng.normal(0, sigma), 0.10, 0.10) for k in range(70)]
            rows = to_rows(src)
            for i, (_, mod, p) in enumerate(VARIANTS[:4]):
                at = run(mod, p, rows)[0]
                if at is None or at < 104.0 or at - 104.0 > 5.0:
                    miss[i] += 1
                else:
                    lat[i].append(at - 104.0)
        print('  %4.0f | %s | 지연 p50 %s' % (1000 * sigma, ' '.join('%5.1f%%' % (m / 2) for m in miss),
              ' '.join('%.2f' % np.median(v) if v else '-' for v in lat)), flush=True)
    print('[4-c 걸림 전 래치 확인] 위 4-b의 래치가 104.0 s(걸림 시작) 전이면 미감지에 포함했다.')
    print('[5 모터 정지형 걸림: 명령 0.10, 바퀴 0, 위치 고정(잡음 4 mm)] 100회 래치율')
    rng = np.random.default_rng(9)
    hits = np.zeros(4, int)
    for _ in range(100):
        src = [(102.0 + k * 0.1, rng.normal(0, 0.004), rng.normal(0, 0.004), 0.10, 0.0) for k in range(60)]
        hits += [run(mod, p, to_rows(src))[0] is not None for _, mod, p in VARIANTS[:4]]
    print('  ' + ' '.join('%s=%d%%' % (v[0].split()[0], h) for v, h in zip(VARIANTS[:4], hits)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--part', required=True)
    ap.add_argument('--assume', nargs='*', default=[])
    ap.add_argument('--bags', nargs='*', default=[])
    a = ap.parse_args()
    rclpy.init()
    {'1': lambda: part1(a.assume, a.bags), '2': lambda: part2(a.bags), '3': lambda: part3(a.bags), '4': part4}[a.part]()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
