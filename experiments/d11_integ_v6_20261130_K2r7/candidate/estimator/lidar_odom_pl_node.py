#!/usr/bin/env -S python3 -s
"""[12-01 후보 — **기각. 배포·실행에 쓰지 않는다**] 정지 상태를 이동으로 보는 경우가 늘어 합격 조건을 통과하지 못했다
(integ/STALL_ANALYSIS_20261201.md §수정 후보). 기록과 비교용으로만 보존한다.

LiDAR odometry의 점-선 정합판. 기존 노드를 상속해 **정합 함수(icp_2d)만** 바꾼다. 기본 배포에 포함하지 않는다.

문제: 기존 점-점 ICP는 벽 점들이 '가장 가까운 점'으로 이전 위치에 붙으려 해, 벽을 따라 이동하는 양을 실제보다 작게(평행 벽에서는 0으로)
      추정한다. Safety Gate는 그 결과를 '바퀴는 도는데 움직이지 않음'으로 판정한다(integ/STALL_ANALYSIS_20261201.md).
바꾼 것:
  ① 점-선 오차: 기준 스캔의 각 점에서 선의 법선 n을 구하고 n·(R p + t − q)만 줄인다. 벽을 따라 미끄러지는 방향은 벽 점이 끌어당기지 않아,
     문틀·기둥·가구 모서리처럼 그 방향을 알려 주는 점의 정보가 살아난다.
  ② 퇴화 방향 처리(Zhang·Singh 2016의 해 재사상): 정보가 거의 없는 방향의 갱신은 0으로 둔다. **이동 예측(등속·바퀴값)을 넣지 않는다.**
     특징이 전혀 없는 통로에서는 지금처럼 '이동 0'이 나오며, 이 경우의 STALL 판정(안전 쪽)은 바뀌지 않는다.
바꾸지 않는 것: 토픽·메시지·keyframe 규칙·속도 평활·Safety Gate의 문턱과 판정.
"""
import math

import numpy as np
import rclpy

from limo_capstone.lidar_scan_matcher_odom_node import LidarScanMatcherOdomNode

NEIGHBORS = 3            # 법선 추정에 쓰는 좌우 이웃 수
NEIGHBOR_GAP = 0.20      # 이웃으로 인정하는 최대 거리[m] + 거리에 비례한 몫
LINE_RATIO = 0.08        # 이웃의 작은/큰 고유값 비가 이보다 작아야 '선'
HUBER = 0.02             # 이상치 가중을 줄이기 시작하는 오차[m]
DEGENERATE_RATIO = 0.012 # 병진 정보의 작은/큰 고유값 비가 이보다 작으면 그 방향은 관측되지 않는 것으로 본다


def line_normals(pts: np.ndarray):
    """스캔 순서의 이웃으로 각 점의 법선과 '선인지' 여부를 구한다."""
    n = len(pts)
    normals = np.zeros((n, 2))
    good = np.zeros(n, dtype=bool)
    rng = np.hypot(pts[:, 0], pts[:, 1])
    for i in range(n):
        lo, hi = max(0, i - NEIGHBORS), min(n, i + NEIGHBORS + 1)
        near = pts[lo:hi]
        gap = NEIGHBOR_GAP + 0.03 * rng[i]
        near = near[np.sum((near - pts[i]) ** 2, axis=1) <= (gap * 1.5) ** 2]
        if len(near) < 4:
            continue
        c = near - near.mean(axis=0)
        w, v = np.linalg.eigh(c.T @ c)
        if w[1] > 1e-9 and w[0] / w[1] < LINE_RATIO:
            normals[i], good[i] = v[:, 0], True
    return normals, good


class PointToLineOdomNode(LidarScanMatcherOdomNode):
    def __init__(self):
        super().__init__()
        self.degenerate_scans = 0
        self._ref_id, self._ref = None, None
        self.get_logger().info('LiDAR odom: 점-선 정합 후보(12-01) 사용')

    def icp_2d(self, src_pts: np.ndarray, dst_pts: np.ndarray, init_T: np.ndarray) -> np.ndarray:
        if self._ref_id is not dst_pts:                       # keyframe이 바뀔 때만 법선을 다시 구한다
            self._ref_id, self._ref = dst_pts, line_normals(dst_pts)
        normals, good = self._ref
        ref, nrm = dst_pts[good], normals[good]
        T = init_T.copy()
        max_d2 = self.max_dist * self.max_dist
        inlier_cnt, degenerate = 0, False
        for _ in range(self.max_iter):
            moved = src_pts @ T[:2, :2].T + T[:2, 2]
            # 겹침 수(Safety Gate가 보는 값)는 기존처럼 모든 기준 점에 대해 센다.
            all_d2 = np.sum((moved[:, None, :] - dst_pts[None, :, :]) ** 2, axis=2)
            inlier_cnt = int(np.count_nonzero(all_d2.min(axis=1) < max_d2))
            if len(ref) < 10 or inlier_cnt < 12:
                break
            d2 = np.sum((moved[:, None, :] - ref[None, :, :]) ** 2, axis=2)
            idx = np.argmin(d2, axis=1)
            keep = d2[np.arange(len(moved)), idx] < max_d2
            if np.count_nonzero(keep) < 10:
                break
            p, q, n = moved[keep], ref[idx[keep]], nrm[idx[keep]]
            r = np.sum(n * (p - q), axis=1)
            J = np.column_stack((n[:, 0], n[:, 1], n[:, 1] * p[:, 0] - n[:, 0] * p[:, 1]))
            w = np.where(np.abs(r) <= HUBER, 1.0, HUBER / np.maximum(np.abs(r), 1e-9))
            H = J.T @ (J * w[:, None])
            g = J.T @ (w * r)
            # 회전을 소거한 병진 정보에서 관측되지 않는 방향을 찾는다.
            Ht = H[:2, :2] - np.outer(H[:2, 2], H[:2, 2]) / max(H[2, 2], 1e-9)
            vals, vecs = np.linalg.eigh(Ht)
            if vals[0] < DEGENERATE_RATIO * max(vals[1], 1e-9):
                degenerate = True
                u = vecs[:, 1]                                 # 관측되는 병진 방향만 남긴 부분공간 + 회전
                B = np.array([[u[0], 0.0], [u[1], 0.0], [0.0, 1.0]])
            else:
                B = np.eye(3)
            try:
                delta = B @ np.linalg.solve(B.T @ H @ B + 1e-9 * np.eye(B.shape[1]), -(B.T @ g))
            except np.linalg.LinAlgError:
                break
            c, s = math.cos(delta[2]), math.sin(delta[2])
            T = np.array([[c, -s, delta[0]], [s, c, delta[1]], [0.0, 0.0, 1.0]]) @ T
            if math.hypot(delta[0], delta[1]) + abs(delta[2]) < 1e-5:
                break
        self.degenerate_scans += degenerate
        self.last_inliers = float(inlier_cnt)
        return T


def main(args=None):
    rclpy.init(args=args)
    node = PointToLineOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
