"""[12-01] 합성 환경 직진에서 기존 점-점 추정기의 출력을 기준본·후보 STALL 노드에 넣어 오탐(이동 중 래치) 수를 비교한다. ROS 통신 없음.

사용(전용 netns, ROS + capstone_ws source): python3 -s -B synthetic_fp.py <compare_synthetic.py 폴더>
학습 메모: 합성 환경·합성 잡음이며 실제 센서 특성은 없다. 같은 위치 열을 두 노드에 넣으므로 차이는 판정 코드에서만 온다.
"""
import sys
from pathlib import Path

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parent))
import replay_nodes as R  # noqa: E402

est_dir = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(est_dir))
import compare_synthetic as C  # noqa: E402


def track(segs, v, noise, seed, steps):
    rng = np.random.default_rng(seed)
    node = C.LidarScanMatcherOdomNode()
    out = []
    node.pub_odom.publish = lambda m: out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                                  m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
    pose = np.zeros(3)
    for k in range(steps):
        s = LaserScan(angle_min=float(C.ANG[0]), angle_max=float(C.ANG[-1]), angle_increment=float(C.ANG[1] - C.ANG[0]), range_min=0.1, range_max=12.0)
        s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
        r = C.cast(pose, segs) + rng.normal(0, noise, C.ANG.size)
        s.ranges = np.where(np.isfinite(r) & (r < 12.0), r, 0.0).astype(float).tolist()
        node.on_scan(s)
        pose = pose + 0.1 * np.array([v * np.cos(pose[2]), v * np.sin(pose[2]), 0.0])
    node.destroy_node()
    return out


rclpy.init()
total = {label: 0 for label, *_ in R.VARIANTS}
only_candidate = 0
print('환경 | v | 잡음 | 래치 수(3 seed): 기준본 / 후보 0.8 s', flush=True)
for env in ('room', 'posts15', 'posts30', 'corridor', 'doors', 'clutter'):
    segs = C.world(env)
    for v in (0.10, 0.14, 0.20):
        for noise in (0.005, 0.015):
            count = {label: 0 for label, *_ in R.VARIANTS}
            for seed in (1, 2, 3):
                t = track(segs, v, noise, seed, 100)
                samples = [(100 + k * 0.1, t[0][1], t[0][2], 0.0, 0.0) for k in range(20)]
                samples += [(102.0 + r[0] - t[0][0], r[1], r[2], 0.14, v) for r in t]
                latched = {}
                for label, mod, window in R.VARIANTS:
                    rig = R.Rig(mod, window)
                    at, seen = rig.run(samples)
                    assert 0 in seen and not seen & {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED}
                    rig.close()
                    latched[label] = at
                    count[label] += at is not None
                only_candidate += latched['후보 0.8 s'] is not None and latched['기준본'] is None
            for k in total:
                total[k] += count[k]
            print('%-9s %.2f %.3f | %d / %d' % (env, v, noise, count['기준본'], count['후보 0.8 s']), flush=True)
print('합계(108회 중)', total, '| 후보에서만 래치', only_candidate)
rclpy.shutdown()
