"""[12-01 연구] 합성 환경: 제거 점의 분포(특징 손실), 변형별 이동 추정·정지 흔들림·지나가는 사람, Hessian 관측성과 공분산 보정도.

사용(전용 netns): python3 -s -B icp_synth.py <compare_synthetic 폴더> <배포 판 소스> (환경변수 PARTS=a,b,c)
"""
import math
import os
import sys
from pathlib import Path

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan

sys.path.insert(0, sys.argv[2])
sys.path.insert(1, sys.argv[1])
sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare_synthetic as C  # noqa: E402
import icp_variants as V  # noqa: E402

ENVS = ('room', 'posts15', 'posts30', 'corridor', 'doors', 'clutter')
LASER_X = 0.103


def hit_forward_normal(pose, segs):
    """광선마다 맞은 면의 법선이 진행 방향(x)을 보는가(|n_x| > 0.5) = 앞뒤 이동을 알려 주는 점."""
    best = np.full(C.ANG.size, np.inf)
    info = np.zeros(C.ANG.size, bool)
    for a, b in segs:
        d = C.cast(pose, [(a, b)])
        e = np.subtract(b, a).astype(float)
        nx = abs(-e[1]) / max(np.linalg.norm(e), 1e-9)
        closer = d < best
        best[closer] = d[closer]
        info[closer] = nx > 0.5
    return info


def drive(variant, segs, v, noise, seed, n=100, mover=None, collect=False):
    rng = np.random.default_rng(seed)
    node = V.make(variant)
    out = []
    node.pub_odom.publish = lambda m: out.append((m.pose.pose.position.x, m.pose.pose.position.y))
    pose = np.zeros(3)
    removed = {True: [0, 0], False: [0, 0]}          # 정보 점 여부 → [제거, 전체]
    obs, err = [], []
    for k in range(n):
        walls = segs + (mover(k * 0.1) if mover else [])
        s = LaserScan(angle_min=float(C.ANG[0]), angle_max=float(C.ANG[-1]), angle_increment=float(C.ANG[1] - C.ANG[0]),
                      range_min=0.1, range_max=12.0)
        s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
        true_r = C.cast(pose, walls)
        r = true_r + rng.normal(0, noise, C.ANG.size)
        s.ranges = np.where(np.isfinite(r) & (r < 12.0), r, 0.0).astype(float).tolist()
        key = node.keyframe_pts
        node.last = None
        node.on_scan(s)
        if collect and key is not None and node.last is not None:
            src, used, valid, moved, nn, dist = node.last
            ranges = np.asarray(s.ranges)
            ray = np.where((ranges >= 0.15) & (ranges <= 9.5))[0]          # scan_to_points와 같은 선택
            info = hit_forward_normal(pose, walls)[ray]
            for flag in (True, False):
                m = valid & (info == flag)
                removed[flag][0] += int((m & ~used).sum())
                removed[flag][1] += int(m.sum())
            o = V.observability(key, nn, valid, moved, dist)
            if o and len(out) > 1:
                obs.append(o)
                err.append(abs((out[-1][0] - out[-2][0]) - v * 0.1))
        pose = pose + 0.1 * np.array([v, 0.0, 0.0])
    node.destroy_node()
    return np.array(out), removed, obs, err


def window_share(track, thr=0.025):
    sp = [min(math.dist(track[i - 2], track[i]) / 0.2, math.dist(track[max(i - 8, 0)], track[i]) / (0.1 * min(i, 8))) for i in range(6, len(track))]
    return float(np.mean(np.array(sp) >= thr))


def part_a():
    print('[a 제거 점 분포] 직진 0.10, 거리 잡음 5 mm, 3 seed. 정보 점 = 진행 방향을 보는 면(|n_x|>0.5)의 점')
    print('환경 | 변형 | 정보 점 비중 | 제거율: 정보 점 / 그 밖 | 추정 이동/참')
    for env in ENVS:
        segs = C.world(env)
        for variant in ('trim85', 'trim95', 'huber', 'mad'):
            rm = {True: [0, 0], False: [0, 0]}
            ratio = []
            for seed in (1, 2, 3):
                tr, r, _, _ = drive(variant, segs, 0.10, 0.005, seed, collect=True)
                for k in rm:
                    rm[k][0] += r[k][0]
                    rm[k][1] += r[k][1]
                ratio.append(math.dist(tr[0], tr[-1]) / (0.10 * 0.1 * 99))
            total = rm[True][1] + rm[False][1]
            f = lambda k: 100 * rm[k][0] / max(rm[k][1], 1)
            print('%-8s | %-6s | %5.1f%% | %5.1f%% / %5.1f%% | %4.0f%%' % (env, variant, 100 * rm[True][1] / max(total, 1), f(True), f(False),
                                                                   100 * np.mean(ratio)), flush=True)


def part_b():
    print('\n[b 변형 비교] 이동 추정/참(0.10, 5 mm) | 정지(15 mm) 속도>=0.025 비율(0.8 창 최소)·순이동[m] | 지나가는 상자(정지 로봇) 순이동·비율')

    def walker(t):                                    # 0.4 m 상자가 앞 1.0 m를 0.5 m/s로 가로지르기를 반복
        y = -1.2 + (0.5 * t) % 2.4
        return C.box(1.0, y, 0.4, 0.4)
    room = C.world('room')
    for variant in V.VARIANTS:
        cells = []
        for env in ENVS:
            tr = [drive(variant, C.world(env), 0.10, 0.005, s)[0] for s in (1, 2, 3)]
            cells.append('%s %3.0f%%' % (env, 100 * np.mean([math.dist(t[0], t[-1]) / (0.10 * 0.1 * 99) for t in tr])))
        still = [drive(variant, C.world(e), 0.0, 0.015, 1)[0] for e in ENVS]
        walk = [drive(variant, room, 0.0, 0.005, s, mover=walker)[0] for s in (1, 2, 3)]
        walk_c = [drive(variant, C.world('corridor'), 0.0, 0.005, s, mover=walker)[0] for s in (1, 2, 3)]
        print('%-7s | %s' % (variant, ', '.join(cells)))
        print('        | 정지: %4.1f%% · 최대 %.3f m | 상자(방): 최대 순이동 %.3f m, 비율 %4.1f%% | 상자(통로): %.3f m, %4.1f%%' % (
            100 * np.mean([window_share(t) for t in still]), max(math.dist(t[0], t[-1]) for t in still),
            max(np.max(np.linalg.norm(t - t[0], axis=1)) for t in walk), 100 * np.mean([window_share(t) for t in walk]),
            max(np.max(np.linalg.norm(t - t[0], axis=1)) for t in walk_c), 100 * np.mean([window_share(t) for t in walk_c])), flush=True)


def part_c():
    print('\n[c Hessian 관측성·공분산] trim85, 직진 0.10. 전방 정보/점(점-선, 회전 소거) | 예측 전방 σ[mm] | 실제 장당 전방 오차[mm] p50/p95')
    for noise in (0.005, 0.015):
        for env in ENVS:
            for variant in ('trim85', 'huber'):
                obs, err = [], []
                tr_all = []
                for seed in (1, 2, 3):
                    tr, _, o, e = drive(variant, C.world(env), 0.10, noise, seed, collect=True)
                    obs += o
                    err += e
                    tr_all.append(math.dist(tr[0], tr[-1]) / (0.10 * 0.1 * 99))
                o = np.array(obs)
                print('%2.0f mm %-8s %-6s | 성공 %4.0f%% | 정보 %.4f (p10 %.4f) | λmin %.4f | σ예측 %.2f | 오차 %.2f / %.2f' % (
                    1000 * noise, env, variant, 100 * np.mean(tr_all), np.median(o[:, 0]), np.percentile(o[:, 0], 10), np.median(o[:, 1]),
                    1000 * np.median(o[:, 2]), 1000 * np.median(err), 1000 * np.percentile(err, 95)), flush=True)


if __name__ == '__main__':
    rclpy.init()
    for part in (os.environ.get('PARTS') or 'a,b,c').split(','):
        {'a': part_a, 'b': part_b, 'c': part_c}[part]()
    rclpy.shutdown()
