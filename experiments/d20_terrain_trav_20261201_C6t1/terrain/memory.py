"""미관측 영역 처리: odom 좌표의 위험 기억과 자료 시한(ROS 없음). 연구용 — 주행에 연결하지 않는다.

원칙
  - 기억은 **위험만** 만든다. 지금 프레임이 확인하지 않은 칸을 FREE로 만들지 않는다(사각에 들어간 바닥은 '모름').
  - 위험은 지우지 않는다(명시적 reset 만). 사각·가림·측정 없음은 위험이 사라진 증거가 아니다.
  - 최신 프레임이 시한을 넘기거나, 시각이 거꾸로 가거나, 자세가 무효면 FREE가 하나도 없다.
  - 자세(odom) 오차는 모른다: 위험 칸을 pad_cells 만큼 넓혀 기억한다. odom이 크게 틀리면 위치도 틀린다.
"""
from __future__ import annotations

import math

import numpy as np

import analyze as A


class TerrainMemory:
    def __init__(self, p: A.Params = A.Params(), stale_s=0.5, pad_cells=1, jump_m=0.30, jump_rad=math.radians(30)):
        self.p, self.stale_s, self.pad, self.jump_m, self.jump_rad = p, stale_s, pad_cells, jump_m, jump_rad
        self.reset()

    def reset(self):
        self.hazard = {}                       # (odom 칸) → 마지막으로 본 시각
        self.last = None                       # (stamp, pose, cost)
        self.flags = set()

    @staticmethod
    def _pose_ok(pose):
        return pose is not None and len(pose) == 3 and all(math.isfinite(v) for v in pose)

    def _to_odom(self, x, y, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * x - s * y, pose[1] + s * x + c * y

    def update(self, result, pose, stamp):
        """analyze 결과(그 프레임의 몸체 좌표)와 그 시각의 odom 자세. 쓸 수 없는 입력이면 False."""
        if not (math.isfinite(stamp) and self._pose_ok(pose)):
            self.last = None
            self.flags.add('INVALID_INPUT')
            return False
        if self.last is not None:
            t0, p0, _ = self.last
            if stamp <= t0:
                self.last = None
                self.flags.add('TIME_NOT_INCREASING')
                return False
            dyaw = math.atan2(math.sin(pose[2] - p0[2]), math.cos(pose[2] - p0[2]))
            if math.hypot(pose[0] - p0[0], pose[1] - p0[1]) > self.jump_m or abs(dyaw) > self.jump_rad:
                self.flags.add('POSE_JUMP(remembered hazard positions unreliable)')
        if not result.get('ok'):
            self.last = None
            return False
        xs, ys = A.cell_centers(self.p)
        for i, j in zip(*np.nonzero(result['cost'] == A.LETHAL)):
            ox, oy = self._to_odom(xs[i], ys[j], pose)
            ci, cj = int(math.floor(ox / self.p.cell)), int(math.floor(oy / self.p.cell))
            for a in range(-self.pad, self.pad + 1):
                for b in range(-self.pad, self.pad + 1):
                    self.hazard[(ci + a, cj + b)] = stamp
        self.last = (stamp, tuple(pose), result['cost'].copy())
        return True

    def query(self, pose, now, x_min=0.0):
        """지금 자세의 몸체 격자(x_min 부터: 사각 포함). 반환 (cost, xs, ys)."""
        p = self.p
        nx = int(round((p.x_max - x_min) / p.cell))
        xs = x_min + (np.arange(nx) + 0.5) * p.cell
        ys = A.cell_centers(p)[1]
        cost = np.full((nx, len(ys)), A.UNKNOWN, np.int8)
        if not self._pose_ok(pose) or not math.isfinite(now):
            return cost, xs, ys
        if self.last is not None:
            stamp, p0, cur = self.last
            # 현재 프레임의 FREE: 시한 안이고 그 뒤로 거의 움직이지 않았을 때만, 같은 몸체 칸에 한해
            moved = math.hypot(pose[0] - p0[0], pose[1] - p0[1])
            turned = abs(math.atan2(math.sin(pose[2] - p0[2]), math.cos(pose[2] - p0[2])))
            if 0 <= now - stamp <= self.stale_s and moved <= 0.5 * p.cell and turned <= math.radians(2):
                off = int(round((p.x_min - x_min) / p.cell))
                block = cost[off:off + cur.shape[0]]
                block[cur[:block.shape[0]] == A.FREE] = A.FREE
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                ox, oy = self._to_odom(x, y, pose)
                if (int(math.floor(ox / p.cell)), int(math.floor(oy / p.cell))) in self.hazard:
                    cost[i, j] = A.LETHAL
        return cost, xs, ys
