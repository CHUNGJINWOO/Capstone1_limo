"""[후보 조정 1회] r1 후보가 불합격한 원인(잡음 15 mm에서 법선이 흔들려 관측되지 않는 방향에 가짜 정보가 생김 → 정지를 이동으로 봄)을
겨냥해 법선 이웃 수·선 판정·퇴화 문턱을 바꿔 본다. **합격 조건은 실행 전에 고정한다:**
  ① 정지: 합성 모든 환경에서 >=0.025 비율 ≤ 기존+5 %p, 누적 이동 ≤ 0.02 m ② 실차 정지 기록의 >=0.025 비율 ≤ 기존
  ③ 특징 없는 통로에서 가짜 이동 없음(①에 포함) ④ 구조가 있는 통로의 이동 추정이 기존보다 나음.
"""
import math
import sys
from pathlib import Path

import numpy as np
import rclpy

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / 'candidate/estimator'))
import compare_synthetic as S  # noqa: E402
import compare_real_bags as R  # noqa: E402
import lidar_odom_pl_node as P  # noqa: E402

CONFIGS = {'p2p': None, 'A_r1': (3, 0.08, 0.012), 'B': (6, 0.05, 0.012), 'C': (6, 0.05, 0.04), 'D': (8, 0.03, 0.08)}


def real_stationary(cls, bag):
    scans, wheel = R.load(bag)
    wt = np.array([w[0] for w in wheel])
    node = cls()
    est = []
    node.pub_odom.publish = lambda m: est.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y))
    for s in scans:
        node.on_scan(s)
    node.destroy_node()
    high = n = run = longest = 0
    for i in range(2, len(est)):
        t, dt = est[i][0], est[i][0] - est[i - 2][0]
        j = min(int(np.searchsorted(wt, t)), len(wheel) - 1)
        if not 0 < dt <= 0.45 or abs(wt[j] - t) > 0.3 or abs(wheel[j][1]) >= 0.005 or abs(wheel[j][2]) >= 0.01:
            run = 0
            continue
        v = math.dist(est[i - 2][1:], est[i][1:]) / dt
        n += 1
        high += v >= 0.025
        run = run + 1 if v < 0.025 else 0
        longest = max(longest, run)
    return n, 100 * high / max(n, 1), longest / 10


rclpy.init()
bags = sys.argv[1:]
for name, cfg in CONFIGS.items():
    if cfg:
        P.NEIGHBORS, P.LINE_RATIO, P.DEGENERATE_RATIO = cfg
    cls = S.LidarScanMatcherOdomNode if cfg is None else P.PointToLineOdomNode
    for bag in bags:
        n, high, longest = real_stationary(cls, bag)
        print('%-5s real_stop %-28s n=%d >=.025 %.1f%% 최장<.025 %.1f s' % (name, bag.split('/')[-2][-28:], n, high, longest), flush=True)
    for env in ('corridor', 'posts30', 'doors', 'room', 'posts60'):
        for label, v in (('stop', 0.0), ('v0.10', 0.10)):
            g = [S.run(cls, S.world(env), v, 0.0, 0.015, seed, 100) for seed in (1, 2)]
            if v:
                print('%-5s %-8s %-5s 이동 %.0f%% 최장<.025 %.1f s' % (name, env, label, 100 * np.mean([x['moved'] / x['truth'] for x in g]),
                                                               max(x['longest_low_s'] for x in g)), flush=True)
            else:
                print('%-5s %-8s %-5s 누적 %.3f m >=.025 %.0f%% 최장<.025 %.1f s' % (name, env, label, max(x['moved'] for x in g),
                                                                       100 * max(x['high_share'] for x in g), max(x['longest_low_s'] for x in g)), flush=True)
rclpy.shutdown()
