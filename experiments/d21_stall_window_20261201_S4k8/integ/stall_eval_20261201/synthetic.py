"""[12-01] PLAN.md의 3·4번 + 추정기 원인 비교: 합성 환경에서 배포 판 점-점 추정기를 돌려 두 STALL 노드에 넣는다(ROS 통신 없음).

사용(전용 netns, ROS source): python3 -s -B synthetic.py <d15 stall_window> <compare_synthetic 폴더> <배포 판 limo_capstone 소스 폴더>
"""
import math
import os
import sys
from pathlib import Path

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

sys.path.insert(0, sys.argv[1])
sys.path.insert(0, str(Path(sys.argv[1]).resolve().parent / 'field'))
sys.path.insert(0, sys.argv[3])
sys.path.insert(1, sys.argv[2])
import replay_nodes as R  # noqa: E402
import compare_synthetic as C  # noqa: E402  (환경·광선 투사. 추정기는 아래의 배포 판을 쓴다)
from limo_capstone import lidar_scan_matcher_odom_node as M  # noqa: E402

VARIANTS = (('기준본', R.BASE, None), ('후보 0.8', R.CAND, 0.8))
ENVS = ('room', 'posts15', 'posts30', 'corridor', 'doors', 'clutter')


def script(kind, v):
    """[(vx, wz, 지속 표본 수)] 10 Hz."""
    if kind == 'straight':
        return [(v, 0.0, 100)]
    if kind == 'arc':
        return [(v, 0.3, 100)]
    return [(v, 0.0, 40), (0.0, 0.0, 30), (v, 0.0, 40)]          # 일시 정지 후 재출발


def estimate(segs, plan, noise, seed, trim=85.0):
    rng = np.random.default_rng(seed)
    node = M.LidarScanMatcherOdomNode()
    node.trim_pct = trim
    out, diag = [], []
    node.pub_odom.publish = lambda m: out.append((m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
    node.pub_lat.publish = lambda m: diag.append(m.data[3])
    pose, k, rows = np.zeros(3), 0, []
    for v, w, n in plan:
        for _ in range(n):
            s = LaserScan(angle_min=float(C.ANG[0]), angle_max=float(C.ANG[-1]), angle_increment=float(C.ANG[1] - C.ANG[0]),
                          range_min=0.1, range_max=12.0)
            s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
            r = C.cast(pose, segs) + rng.normal(0, noise, C.ANG.size)
            s.ranges = np.where(np.isfinite(r) & (r < 12.0), r, 0.0).astype(float).tolist()
            node.on_scan(s)
            x, y, vx = out[-1]
            rows.append((102.0 + k * 0.1, x, y, v if v >= 0.02 else 0.0, v, pose[0], pose[1]))
            pose = pose + 0.1 * np.array([v * math.cos(pose[2]), v * math.sin(pose[2]), w])
            k += 1
    node.destroy_node()
    return rows, diag


def run(rows, mod, window, wz_cmd=None):
    warm = [(100.0 + k * 0.1, rows[0][1], rows[0][2], 0.0, 0.0) for k in range(20)]
    rig = R.Rig(mod, window)
    latched, seen = rig.run(warm + [tuple(r[:5]) for r in rows])
    assert 0 in seen and not seen & {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED}
    rig.close()
    return latched


def main():
    rclpy.init()
    parts = set((os.environ.get('PARTS') or 'a,b,c').split(','))
    if 'a' in parts:
        part_a()
    if 'b' in parts:
        part_b()
    if 'c' in parts:
        part_c()
    rclpy.shutdown()


def part_a():
    print('[3-a 이동 중 오작동] 환경 | 동작 | v | 거리 잡음 | 추정 이동/참 | inlier 중앙값 | 래치(3 seed) 기준본/후보')
    total = {label: 0 for label, *_ in VARIANTS}
    n = 0
    for env in ENVS:
        segs = C.world(env)
        for kind, v in (('straight', 0.08), ('straight', 0.10), ('straight', 0.14), ('arc', 0.10), ('pause', 0.10)):
            for noise in (0.005, 0.015):
                count = {label: 0 for label, *_ in VARIANTS}
                ratios, inl = [], []
                for seed in (1, 2, 3):
                    rows, diag = estimate(segs, script(kind, v), noise, seed)
                    est = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(rows[::10], rows[10::10]))
                    tru = sum(math.dist(a[5:7], b[5:7]) for a, b in zip(rows[::10], rows[10::10]))
                    ratios.append(est / max(tru, 1e-9))
                    inl.append(np.median(diag))
                    for label, mod, window in VARIANTS:
                        count[label] += run(rows, mod, window) is not None
                    n += 1
                for key in total:
                    total[key] += count[key]
                print('%-8s %-8s %.2f %.3f | %4.0f%% | %3.0f | %d / %d' % (env, kind, v, noise, 100 * np.mean(ratios), np.mean(inl),
                                                                       count['기준본'], count['후보 0.8']), flush=True)
    print('합계(%d회 중) %s' % (n, total))


def part_b():
    print('\n[3-b 걸림: 이동 2 s 뒤 위치 고정 + 위치 잡음, 명령·바퀴 0.10] 잡음 σ[mm] | 5 s 미감지(200회) 기준본/후보 | 지연 p50 기준본/후보')
    for sigma in (0.0, 0.002, 0.004, 0.008):
        res = {label: [] for label, *_ in VARIANTS}
        rng = np.random.default_rng(int(sigma * 1e4) + 1)
        for _ in range(200):
            rows = [(102.0 + k * 0.1, 0.01 * k + rng.normal(0, sigma), rng.normal(0, sigma), 0.10, 0.10) for k in range(20)]
            rows += [(104.0 + k * 0.1, 0.19 + rng.normal(0, sigma), rng.normal(0, sigma), 0.10, 0.10) for k in range(70)]
            for label, mod, window in VARIANTS:
                at = run(rows, mod, window)
                res[label].append(None if at is None or at - 104.0 > 5.0 else at - 104.0)
        cell = []
        for label, *_ in VARIANTS:
            hit = [d for d in res[label] if d is not None]
            cell.append((100 * (1 - len(hit) / 200), np.median(hit) if hit else float('nan')))
        print('%4.0f | %5.1f%% / %5.1f%% | %.2f / %.2f' % (1000 * sigma, cell[0][0], cell[1][0], cell[0][1], cell[1][1]), flush=True)
    print('\n[4 제자리 회전 걸림] 명령 vx 0 (회전 명령만): ', end='')
    rows = [(102.0 + k * 0.1, 0.0, 0.0, 0.0, 0.0) for k in range(60)]
    print({label: run(rows, mod, window) for label, mod, window in VARIANTS}, '(None = 판정 평가 안 됨. 두 방식 공통)')


def part_c():
    print('\n[원인 비교: 추정기 잘라내기 비율] 환경 | 직진 0.10, 잡음 5 mm | 추정 이동/참: trim 85(배포) / 99.9(끔) | 정지 누적 이동[m]: 85 / 99.9')
    for env in ENVS:
        segs = C.world(env)
        cell = []
        for trim in (85.0, 99.9):
            rows, _ = estimate(segs, [(0.10, 0.0, 100)], 0.005, 1, trim)
            still, _ = estimate(segs, [(0.0, 0.0, 100)], 0.015, 1, trim)
            cell.append((100 * math.dist(rows[0][1:3], rows[-1][1:3]) / math.dist(rows[0][5:7], rows[-1][5:7]),
                         math.dist(still[0][1:3], still[-1][1:3])))
        print('%-8s | %4.0f%% / %4.0f%% | %.3f / %.3f' % (env, cell[0][0], cell[1][0], cell[0][1], cell[1][1]), flush=True)


if __name__ == '__main__':
    main()
