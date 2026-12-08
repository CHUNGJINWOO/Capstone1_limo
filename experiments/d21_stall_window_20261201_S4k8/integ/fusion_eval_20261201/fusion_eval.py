"""[12-01 연구, 미적용] PLAN.md의 비교: F4(ICP 단독)·PLICP·PLICP+IMU, 그리고 자이로를 쓴 제자리 회전 걸림 신호.

rosbag 읽기 전용·합성. 어떤 노드도 로봇에 연결하지 않는다.
사용(전용 netns, ROS source): python3 -s -B fusion_eval.py synth|real|spin <d15 stall_window> <icp 평가 폴더> <배포 판 소스>
                              <compare_synthetic 폴더> <plicp 후보 폴더> [bag ...]
"""
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, LaserScan

MODE, WIN, EVAL, F4SRC, SYN, PLI = sys.argv[1:7]
for p in (WIN, str(Path(WIN).resolve().parent / 'field'), F4SRC, EVAL, PLI):
    sys.path.insert(0, p)
sys.path.insert(1, SYN)
import eval_window as E  # noqa: E402
import icp_variants as V  # noqa: E402
import plicp_odom_core as P  # noqa: E402

KINDS = ('F4', 'PLICP', 'PLICP+IMU')
stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Runner:
    """공통 인터페이스: step(scan, gyro_z) → (t, x, y, vx, wz, vy, 퇴화, 처리 ms)."""

    def __init__(self, kind):
        self.kind = kind
        if kind == 'F4':
            self.node = V.make('trim85')
            self.out = []
            self.node.pub_odom.publish = lambda m: self.out.append((stamp(m), m.pose.pose.position.x, m.pose.pose.position.y,
                                                                    m.twist.twist.linear.x, m.twist.twist.angular.z, m.twist.twist.linear.y))
            self.ms = 0.0
            self.node.pub_lat.publish = lambda m: setattr(self, 'ms', m.data[0])
        else:
            self.est = P.PlIcpOdometryEstimator(P.PlIcpConfig(enable_imu_prior=kind == 'PLICP+IMU'))

    def step(self, s, gyro):
        if self.kind == 'F4':
            n = len(self.out)
            self.node.on_scan(s)
            return self.out[-1] + (False, self.ms) if len(self.out) > n else None
        r = self.est.step(np.asarray(s.ranges, dtype=np.float64), s.header.stamp.sec + s.header.stamp.nanosec * 1e-9, float(s.angle_min),
                          float(s.angle_increment), float(s.range_min), float(s.range_max),
                          imu_wz=gyro if self.kind == 'PLICP+IMU' else 0.0, time_increment=float(s.time_increment), scan_time=float(s.scan_time))
        return None if r is None else (r.stamp_sec, r.x, r.y, r.vx, r.wz, r.vy, r.degenerate, r.compute_ms)

    def close(self):
        if self.kind == 'F4':
            self.node.destroy_node()


def synth():
    import compare_synthetic as C

    def drive(kind, segs, v, noise, seed, mover=None, n=100):
        rng = np.random.default_rng(seed)
        run = Runner(kind)
        pose, rows = np.zeros(3), []
        for k in range(n):
            s = LaserScan(angle_min=float(C.ANG[0]), angle_max=float(C.ANG[-1]), angle_increment=float(C.ANG[1] - C.ANG[0]),
                          range_min=0.1, range_max=12.0)
            s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
            r = C.cast(pose, segs + (mover(k * 0.1) if mover else [])) + rng.normal(0, noise, C.ANG.size)
            s.ranges = np.where(np.isfinite(r) & (r < 12.0), r, 0.0).astype(float).tolist()
            o = run.step(s, float(rng.normal(0, 0.002)))
            if o:
                rows.append(o)
            pose = pose + 0.1 * np.array([v, 0.0, 0.0])
        run.close()
        return rows

    def share(rows):
        tr = [r[:4] for r in rows]
        sp = E.speeds(tr, ('min', 0.8))[10:]
        return float(np.mean([x >= 0.025 for _, x in sp]))

    def walker(t):
        return C.box(1.0, -1.2 + (0.5 * t) % 2.4, 0.4, 0.4)
    envs = ('room', 'posts15', 'posts30', 'corridor', 'doors', 'clutter')
    for noise in (0.005, 0.015):
        print('[합성 직진 0.10, 거리 잡음 %d mm, 3 seed] 방식 | 환경별 추정 이동/참 (퇴화 표시 비율)' % (1000 * noise))
        for kind in KINDS:
            cell = []
            for env in envs:
                res = [drive(kind, C.world(env), 0.10, noise, s) for s in (1, 2, 3)]
                cell.append('%s %3.0f%%(%2.0f)' % (env, 100 * np.mean([math.dist(r[0][1:3], r[-1][1:3]) / 0.99 for r in res]),
                                                  100 * np.mean([x[6] for r in res for x in r])))
            print('  %-9s | %s' % (kind, ', '.join(cell)), flush=True)
    print('[정지, 잡음 15 mm / 지나가는 상자] 방식 | 정지 속도>=0.025(0.8 창)·순이동 | 상자 방·통로: 최대 순이동, 비율')
    for kind in KINDS:
        still = [drive(kind, C.world(e), 0.0, 0.015, 1) for e in envs]
        walk = [[drive(kind, C.world(e), 0.0, 0.005, s, walker) for s in (1, 2, 3)] for e in ('room', 'corridor')]
        far = lambda rs: max(max(math.dist(r[0][1:3], x[1:3]) for x in r) for r in rs)
        print('  %-9s | %4.1f%% · %.3f m | %.3f m %4.1f%% · %.3f m %4.1f%% | %.1f ms' % (
            kind, 100 * np.mean([share(r) for r in still]), max(math.dist(r[0][1:3], r[-1][1:3]) for r in still),
            far(walk[0]), 100 * np.mean([share(r) for r in walk[0]]), far(walk[1]), 100 * np.mean([share(r) for r in walk[1]]),
            np.median([x[7] for r in still for x in r])), flush=True)


def load(path):
    types = {'/scan': LaserScan, '/odom': Odometry, '/imu': Imu}
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    d = {k: [] for k in types}
    while r.has_next():
        topic, raw, _ = r.read_next()
        d[topic].append(deserialize_message(raw, types[topic]))
    wheel = np.array(sorted((stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z) for m in d['/odom']))
    imu = np.array(sorted((stamp(m), m.angular_velocity.z) for m in d['/imu']))
    return d['/scan'], wheel, imu


def real(paths):
    from icp_real import gate_still_share
    data = {k: {'still': [], 'moving': [], 'ratio': [], 'gate': [], 'degen': {'still': [], 'moving': []}, 'low': [0, 0, 0, 0], 'ms': []} for k in KINDS}
    for path in paths:
        try:
            scans, wheel, imu = load(path)
        except RuntimeError as exc:
            print('OPEN_FAILED', path, str(exc)[:50])
            continue
        if len(scans) < 100 or len(wheel) < 100 or len(imu) < 100:
            print('NO_DATA', path, len(scans), len(wheel), len(imu))
            continue
        scans = scans[:4000]
        wl = [tuple(r) for r in wheel]
        for kind in KINDS:
            run = Runner(kind)
            rows = []
            for s in scans:
                t = stamp(s)
                i = int(np.searchsorted(imu[:, 0], t)) - 1
                o = run.step(s, float(imu[i, 1]) if i >= 0 and t - imu[i, 0] < 0.25 else 0.0)
                if o:
                    rows.append(o)
            run.close()
            d = data[kind]
            four = [r[:4] for r in rows]
            still = E.wheel_mask(four, wl, lambda v, w: abs(v) < 0.005 and abs(w) < 0.01)
            moving = E.wheel_mask(four, wl, lambda v, w: abs(v) >= 0.06)
            d['still'].append((four, still))
            d['moving'].append((four, moving))
            d['gate'].append(gate_still_share([r[:6] for r in rows], still))
            d['degen']['still'] += [r[6] for r, m in zip(rows, still) if m]
            d['degen']['moving'] += [r[6] for r, m in zip(rows, moving) if m]
            d['ms'] += [r[7] for r in rows]
            for seg in E.segments(moving, [r[0] for r in four]):
                for a in range(0, len(seg) - 10, 10):
                    i, j = seg[a], seg[a + 10]
                    part = wheel[np.searchsorted(wheel[:, 0], four[i][0]):np.searchsorted(wheel[:, 0], four[j][0])]
                    if len(part) > 5:
                        ratio = math.dist(four[i][1:3], four[j][1:3]) / (np.mean(np.abs(part[:, 1])) * (four[j][0] - four[i][0]))
                        d['ratio'].append(ratio)
                        degen = np.mean([rows[k][6] for k in range(i, j)]) >= 0.5
                        d['low'][(ratio < 0.5) * 2 + int(degen)] += 1
        print('done', path[-48:], len(scans), flush=True)
    E.WINDOWS = (None, ('min', 0.8))
    for kind in KINDS:
        d = data[kind]
        print('\n== %s | 처리 p50 %.1f ms p95 %.1f ms' % (kind, np.median(d['ms']), np.percentile(d['ms'], 95)))
        for w, n, high, k, miss, delay in E.static_stats(d['still']):
            print('  정지 %-14s 표본 %6d | >=0.025 %5.1f%% | 5 s 미감지 %5.1f%%' % ('현재' if w is None else '최소(현재,0.8)', n, 100 * high, 100 * miss))
        g = [(s, n) for s, n in d['gate'] if n]
        print('  게이트 정지 확인 성립 %5.1f%%' % (100 * sum(s * n for s, n in g) / max(sum(n for _, n in g), 1)))
        for w, n, low, events, longest in E.moving_stats(d['moving']):
            print('  이동 %-14s 표본 %6d | <0.025 %5.1f%% | 1.5 s 지속 %d | 최장 %.2f s' % ('현재' if w is None else '최소(현재,0.8)', n, 100 * low, events, longest))
        r = np.array(d['ratio'] or [float('nan')])
        a, b, c, e = d['low']
        print('  전진 1 s 창 %d개 LiDAR/바퀴 p10 %.2f p50 %.2f p90 %.2f | 0.5 미만 %d개 (%.1f%%)' % (len(r), *np.percentile(r, [10, 50, 90]), c + e,
              100 * (c + e) / max(a + b + c + e, 1)))
        for key in ('still', 'moving'):
            if d['degen'][key]:
                print('  퇴화 표시 비율(%s) %5.1f%%' % ('정지' if key == 'still' else '전진', 100 * np.mean(d['degen'][key])))
        if kind != 'F4' and c + e:
            print('  낮은 창 중 퇴화 표시 %d/%d | 정상 창 중 퇴화 표시 %d/%d' % (e, c + e, b, a + b))


def spin(paths):
    """바퀴 회전 대 자이로: 정상 회전 때의 비 분포, 규칙의 오작동, 걸림 모사(자이로 = 정지 잡음)."""
    ratios, events, rot_time, static_gyro, windows = [], 0, 0.0, [], []
    for path in paths:
        try:
            _, wheel, imu = load(path)
        except RuntimeError:
            continue
        if len(wheel) < 100 or len(imu) < 100:
            continue
        gyro = np.interp(wheel[:, 0], imu[:, 0], imu[:, 1])
        still = (np.abs(wheel[:, 1]) < 0.005) & (np.abs(wheel[:, 2]) < 0.01)
        static_gyro += list(gyro[still][::20])
        t = wheel[0, 0]
        run_from, counted = None, False
        while t + 1.5 < wheel[-1, 0]:
            a, b = np.searchsorted(wheel[:, 0], [t, t + 1.5])
            t += 0.5
            if b - a < 40 or not (np.all(wheel[a:b, 2] >= 0.2) or np.all(wheel[a:b, 2] <= -0.2)):
                continue
            wz, gz = wheel[a:b, 2].mean(), gyro[a:b].mean()
            ratios.append(gz / wz)
            windows.append((path.split('/')[-2][-12:], round(float(wz), 3), round(float(gz), 3)))
            rot_time += 0.5
            events += abs(gz) < 0.3 * abs(wz)
    r = np.array(ratios)
    print('정상 기록의 회전 1.5 s 창 %d개(0.5 s 간격, 약 %.0f s) | 자이로/바퀴 비 p01 %.2f p05 %.2f p50 %.2f p95 %.2f p99 %.2f' % (
        len(r), rot_time, *np.percentile(r, [1, 5, 50, 95, 99])) if len(r) else '회전 창 없음: 평가 못 함')
    print('규칙 |자이로| < 0.3·|바퀴 wz| 성립 창(정상 회전 중 = 오작동 후보): %d' % events)
    for w in [w for w in windows if abs(w[2]) < 0.3 * abs(w[1])][:8]:
        print('   ', w)
    g = np.array(static_gyro)
    if len(g):
        print('정지 자이로 z[rad/s] 평균 %.4f p99 |%.4f| 최대 |%.4f| (n=%d) → 걸림 모사(바퀴 회전, 자이로 정지)에서 |자이로| < 0.3·0.2=0.06 비율 %.2f%%' % (
            g.mean(), np.percentile(np.abs(g), 99), np.abs(g).max(), len(g), 100 * np.mean(np.abs(g) < 0.06)))


rclpy.init()
{'synth': synth, 'real': lambda: real(sys.argv[7:]), 'spin': lambda: spin(sys.argv[7:])}[MODE]()
rclpy.shutdown()
