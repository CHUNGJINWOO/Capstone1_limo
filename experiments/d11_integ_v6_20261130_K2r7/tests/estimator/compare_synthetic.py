"""[추정기 비교·합성] 기존(점-점)과 후보(점-선)에 같은 합성 스캔을 넣어 이동 추정과 STALL 조건(LiDAR<0.025가 1.5 s)을 비교한다.

환경: room(닫힌 방), corridor(평행 벽만), posts15/30/60(기둥 간격 1.5/3/6 m), doors(0.1 m 들어간 문틀 2.5 m 간격),
      clutter(벽 앞 임의 상자), endwall(통로 끝 벽이 6 m 앞). 동작: 직진 0.1·0.2 m/s, 정지, 제자리 회전 0.4 rad/s.
안전 쪽 지표: **정지·특징 없음에서 후보가 이동을 만들어 내면 안 된다**(정지의 >=0.025 표본 비율, 정지 누적 이동).
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'candidate/estimator'))
from limo_capstone.lidar_scan_matcher_odom_node import LidarScanMatcherOdomNode  # noqa: E402
from lidar_odom_pl_node import PointToLineOdomNode  # noqa: E402

ANG = np.linspace(math.radians(-110), math.radians(110), 244)


def box(x, y, w, h):
    return [((x, y), (x + w, y)), ((x + w, y), (x + w, y + h)), ((x + w, y + h), (x, y + h)), ((x, y + h), (x, y))]


def world(kind):
    if kind == 'room':
        return box(-1.5, -1.5, 6.0, 3.0) + [((2.0, 1.5), (2.0, 1.1)), ((3.0, -1.5), (3.0, -1.0))]
    walls = [((-30, 0.9), (60, 0.9)), ((-30, -0.9), (60, -0.9))]
    if kind.startswith('posts'):
        step = int(kind[5:]) / 10.0
        for x in np.arange(0.4, 14.0, step):
            walls += box(x, 0.7, 0.2, 0.2) + box(x + step / 2, -0.9, 0.2, 0.2)
    elif kind == 'doors':
        walls = []
        for side in (0.9, -0.9):
            x = -30.0
            for d in np.arange(0.3 + (side < 0) * 1.2, 14.0, 2.5):
                back = side + math.copysign(0.1, side)
                walls += [((x, side), (d, side)), ((d, side), (d, back)), ((d, back), (d + 0.9, back)), ((d + 0.9, back), (d + 0.9, side))]
                x = d + 0.9
            walls.append(((x, side), (60, side)))
    elif kind == 'clutter':
        r = np.random.default_rng(7)
        for x in np.arange(0.5, 14.0, 1.8):
            side = 1 if r.random() < 0.5 else -1
            w, h = r.uniform(0.15, 0.5), r.uniform(0.1, 0.35)
            walls += box(x + r.uniform(0, 0.6), 0.9 - h if side > 0 else -0.9, w, h)
    elif kind == 'endwall':
        walls.append(((6.0, -0.9), (6.0, 0.9)))
    return walls


def cast(pose, segs):
    x, y, th = pose
    d = np.stack([np.cos(ANG + th), np.sin(ANG + th)], 1)
    o = np.array([x + 0.103 * math.cos(th), y + 0.103 * math.sin(th)])
    out = np.full(ANG.size, np.inf)
    for a, b in segs:
        a = np.array(a, float)
        e = np.array(b, float) - a
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((a - o)[0] * e[1] - (a - o)[1] * e[0]) / den
            u = ((a - o)[0] * d[:, 1] - (a - o)[1] * d[:, 0]) / den
        hit = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
        out[hit] = np.minimum(out[hit], t[hit])
    return out


def run(cls, segs, v, w, noise, seed, steps=140):
    rng = np.random.default_rng(seed)
    node = cls()
    est = []
    node.pub_odom.publish = lambda m: est.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                                                  m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)))
    pose = np.array([0.0, 0.0, 0.0])
    cpu = 0.0
    for k in range(steps):
        s = LaserScan(angle_min=float(ANG[0]), angle_max=float(ANG[-1]), angle_increment=float(ANG[1] - ANG[0]), range_min=0.1, range_max=12.0)
        s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
        r = cast(pose, segs) + rng.normal(0, noise, ANG.size)
        s.ranges = np.where(np.isfinite(r) & (r < 12.0), r, 0.0).astype(float).tolist()
        t0 = time.perf_counter()
        node.on_scan(s)
        cpu += time.perf_counter() - t0
        pose = pose + 0.1 * np.array([v * math.cos(pose[2]), v * math.sin(pose[2]), w])
    node.destroy_node()
    sp = np.array([math.dist(est[i - 2][1:3], est[i][1:3]) / (est[i][0] - est[i - 2][0]) for i in range(12, len(est))])
    run_len = longest = 0
    for s_ in sp:
        run_len = run_len + 1 if s_ < 0.025 else 0
        longest = max(longest, run_len)
    return {'moved': math.dist(est[0][1:3], est[-1][1:3]), 'truth': abs(v) * 0.1 * (len(est) - 1), 'yaw': est[-1][3],
            'yaw_truth': math.remainder(w * 0.1 * (len(est) - 1), 2 * math.pi), 'low_share': float(np.mean(sp < 0.025)),
            'longest_low_s': longest / 10, 'high_share': float(np.mean(sp >= 0.025)), 'ms': 1000 * cpu / steps}


def main(out, envs):
    """환경마다 끝나는 대로 표를 찍고 JSON을 다시 쓴다(중간에 끊겨도 앞 결과가 남는다)."""
    rclpy.init()
    rows = []
    print('env motion noise | p2p: 값 · 최장<0.025[s] · >=0.025[%] · ms | p2l: 같은 항목', flush=True)
    for env in envs:
        segs = world(env)
        for label, v, w in (('v0.10', 0.10, 0.0), ('v0.20', 0.20, 0.0), ('stop', 0.0, 0.0), ('spin', 0.0, 0.4)):
            for noise in (0.005, 0.015):
                cell = []
                for name, cls in (('p2p', LidarScanMatcherOdomNode), ('p2l', PointToLineOdomNode)):
                    g = []
                    for seed in (1, 2):
                        r = run(cls, segs, v, w, noise, seed, 60 if env == 'endwall' else 100)
                        g.append(r)
                        rows.append(dict(r, env=env, motion=label, noise=noise, seed=seed, est=name))
                    if label.startswith('v'):
                        a = '%4.0f%%' % (100 * np.mean([x['moved'] / x['truth'] for x in g]))
                    elif label == 'stop':
                        a = '%.3fm' % max(x['moved'] for x in g)
                    else:
                        a = 'yaw %.3f' % max(abs(math.remainder(x['yaw'] - x['yaw_truth'], 2 * math.pi)) for x in g)
                    cell.append('%-9s %5.1f %4.0f%% %5.1f' % (a, max(x['longest_low_s'] for x in g),
                                                             100 * max(x['high_share'] for x in g), np.mean([x['ms'] for x in g])))
                print('%-9s %-5s %.3f | %-30s | %-30s' % (env, label, noise, cell[0], cell[1]), flush=True)
                json.dump(rows, open(out, 'w'), indent=0)
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2].split(','))
