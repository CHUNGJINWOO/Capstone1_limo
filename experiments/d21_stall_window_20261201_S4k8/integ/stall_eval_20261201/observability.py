"""[12-01 조사] '이 스캔에서는 전진을 판정할 수 없다'를 기존 정보로 알 수 있는가: 합성 환경별 추정 성공률과 후보 지표를 나란히 낸다.

지표: inlier 수(배포 판이 내는 유일한 품질값), 대응점 잔차 중앙값(배포 판은 내지 않아 여기서 계산), 법선 분포의 전방 정보 비율
      (stall_site_check.forward_information, 스캔만으로 계산). 성공률 = 추정 이동/참(직진 0.10, 거리 잡음 5 mm, 3 seed).
사용(전용 netns): python3 -s -B observability.py <d15 stall_window> <compare_synthetic 폴더> <배포 판 소스>
"""
import math
import sys

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from pathlib import Path

sys.path.insert(0, sys.argv[1])
sys.path.insert(0, str(Path(sys.argv[1]).resolve().parent / 'field'))
sys.path.insert(0, sys.argv[3])
sys.path.insert(1, sys.argv[2])
import compare_synthetic as C  # noqa: E402
import stall_site_check as S  # noqa: E402
from limo_capstone import lidar_scan_matcher_odom_node as M  # noqa: E402


def residual(node, pts, key, T):
    moved = pts @ T[:2, :2].T + T[:2, 2]
    return float(np.median(np.sqrt(np.min(np.sum((moved[:, None, :] - key[None, :, :]) ** 2, axis=2), axis=1))))


rclpy.init()
print('환경 | trim | 추정 이동/참 | inlier p50 | 잔차 중앙값[m] | 전방 정보 비율 p50 (p10~p90)')
for env in ('room', 'posts15', 'posts30', 'corridor', 'doors', 'clutter'):
    segs = C.world(env)
    for trim in (85.0, 99.9):
        ratio, inl, res, info = [], [], [], []
        for seed in (1, 2, 3):
            rng = np.random.default_rng(seed)
            node = M.LidarScanMatcherOdomNode()
            node.trim_pct = trim
            out = []
            node.pub_odom.publish = lambda m: out.append((m.pose.pose.position.x, m.pose.pose.position.y))
            pose = np.zeros(3)
            for k in range(100):
                s = LaserScan(angle_min=float(C.ANG[0]), angle_max=float(C.ANG[-1]), angle_increment=float(C.ANG[1] - C.ANG[0]),
                              range_min=0.1, range_max=12.0)
                s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
                r = C.cast(pose, segs) + rng.normal(0, 0.005, C.ANG.size)
                s.ranges = np.where(np.isfinite(r) & (r < 12.0), r, 0.0).astype(float).tolist()
                key = node.keyframe_pts
                node.on_scan(s)
                if key is not None:
                    pts = node.scan_to_points(s)
                    # 키프레임이 이번에 바뀌면 상대 변환이 초기화되므로 그 장은 잔차에서 뺀다.
                    if node.keyframe_pts is key:
                        res.append(residual(node, pts, key, node.T_keyframe_curr))
                    inl.append(node.last_inliers)
                    i = S.forward_information(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
                    if i:
                        info.append(i[0])
                pose = pose + 0.1 * np.array([0.10, 0.0, 0.0])
            ratio.append(math.dist(out[0], out[-1]) / (0.10 * 0.1 * 99))
            node.destroy_node()
        print('%-8s | %4.1f | %4.0f%% | %4.0f | %.4f | %.4f (%.4f~%.4f)' % (env, trim, 100 * np.mean(ratio), np.median(inl), np.median(res),
              np.median(info) if info else float('nan'), *(np.percentile(info, [10, 90]) if info else (float('nan'),) * 2)), flush=True)
rclpy.shutdown()
