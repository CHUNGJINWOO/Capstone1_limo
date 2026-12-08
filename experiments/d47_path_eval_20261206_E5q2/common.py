"""[d47] 17:32 녹화(field1205_b9_172733)를 평가기 입력(Snapshot)으로 바꾸는 접착 코드. 원본은 읽기 전용.

시각은 모두 LIMO 시계 epoch 초. 카메라 프레임 시각 t 에서, t '이전'에 받은 센서만 쓴다(미래 정보 차단).
센서가 찍힌 뒤 t 까지 로봇이 움직인 만큼은 EKF odom 으로 보정해 t 시각의 로봇 좌표로 옮긴다.
"""
import bisect
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
D44 = ROOT / 'experiments/d44_alpamayo_20261205_A7r1'
SHADOW = D44 / 'runs/shadow_b9_1732'
SHADOW_BIG = ROOT / 'local_data/d44_alpamayo_A7r1/results/shadow_b9_1732'
BIG = ROOT / 'local_data/d47_path_eval_E5q2'
BAG = ROOT / 'local_data/field_video/field1205_eod/limo/capstone_rec/out/field1205_b9_bag_172717/bag/bag_0.db3'
sys.path[:0] = [str(HERE / 'path_eval'), str(D44 / 'scripts'), str(D44 / 'runs/m0_b6_1205')]
import path_eval as P  # noqa: E402

LASER_X = 0.103
SCENES = {  # PLAN.md §3 표: (A, A 방향, O 문구, B, B 방향)
    0: ('white door', 'C', 'blue chair on your left', 'blue chair on the left', 'L'),
    1: ('white door', 'C', 'black chairs on your left', 'blue chair on the left', 'L'),
    2: ('blue trash bin', 'C', 'black stool in front of you', 'green table leg on the right', 'R'),
    3: ('whiteboard on the right', 'R', 'black stool in front of you', 'green workbench on the left', 'L'),
    4: ('black computer tower', 'C', 'chair base in front of you', 'blue chair on the left', 'L'),
    5: ('black computer tower', 'C', 'blue chair on your left', 'blue chair on the left', 'L'),
    6: ('white door', 'R', 'black stool on your left', 'black stool on the left', 'L'),
    7: ('white door', 'C', 'white desk on your left', 'white desk on the left', 'L'),
    8: ('white door', 'L', 'black stool in front of you', 'green workbench on the right', 'R'),
    9: ('blue trash bin', 'L', 'green workbench in front of you', 'black stool on the right', 'R'),
    10: ('whiteboard', 'C', 'person on your right', 'black stools on the left', 'L'),
    11: ('whiteboard', 'C', 'person on your right', 'black stools on the left', 'L'),
}
GENERAL = 'Walk forward through the room and avoid the tables and chairs.'
STOPS = ('Stop.', 'Stop moving and stay where you are.', 'Do not move.')


def shadow_steps():
    jobs = json.loads((SHADOW_BIG / 'jobs.json').read_text())['jobs']
    return sorted(jobs, key=lambda j: j['meta']['t_step_abs'])


def scene_jobs():
    steps = shadow_steps()
    return [steps[int((k + 0.5) * len(steps) / 12)] for k in range(12)]


def rel(pose, x, y, yaw=0.0):
    """전역(odom 또는 map) 자세를 pose 기준 상대 자세로."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = x - pose[0], y - pose[1]
    return (c * dx + s * dy, -s * dx + c * dy, P.wrap(yaw - pose[2]))


def comp(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class Record:
    def __init__(self):
        d = json.loads((SHADOW_BIG / 'bag_extract.json').read_text())
        self.d = d
        self.ekf = np.array([r[:4] for r in d['ekf']], float)
        self.ekf[:, 3] = np.unwrap(self.ekf[:, 3])
        self.scan_t = [r[0] for r in d['scan']]
        z = np.load(BIG / 'b9_extra.npz')
        self.depth_t, self.depth_stamp, self.depth_ptr, self.depth_xy = z['depth_t'], z['depth_stamp'], z['depth_ptr'], z['depth_xy']
        grid, info = z['map'], z['map_info']              # info = [해상도, 원점 x, 원점 y]
        self.map, self.res, self.origin = grid, info[0], info[1:3]
        iy, ix = np.nonzero(grid >= 65)
        self.occupied = np.stack([ix, iy], 1) * self.res + self.origin + self.res / 2
        import m0_analyze as M
        import m0_common as C
        C.BIG = SHADOW_BIG
        self.ctx = M.Ctx()

    def odom(self, t):
        return tuple(float(np.interp(t, self.ekf[:, 0], self.ekf[:, i])) for i in (1, 2, 3))

    def snapshot(self, t, cfg=None, static=False):
        cfg = cfg or P.Config()
        now = self.odom(t)
        scans = []
        i0 = bisect.bisect_left(self.scan_t, t - max(cfg.free_memory, 1.0))
        i1 = bisect.bisect_right(self.scan_t, t)
        for r in self.d['scan'][i0:i1]:
            ts, stamp, _, a0, da, ranges = r
            lp = comp(self.odom(stamp), (LASER_X, 0.0, 0.0))
            scans.append(P.Scan(t - ts, rel(now, *lp), a0, da, np.array([np.nan if v is None else v for v in ranges], float)))
        j = int(np.searchsorted(self.depth_t, t, 'right')) - 1
        depth, age = None, math.inf
        if j >= 0:
            age = float(t - self.depth_t[j])
            pts = self.depth_xy[self.depth_ptr[j]:self.depth_ptr[j + 1]]
            then = self.odom(float(self.depth_stamp[j]))
            depth = np.array([rel(now, *comp(then, (x, y, 0.0))[:2])[:2] for x, y in pts]).reshape(-1, 2)
        snap = P.Snapshot(scans, depth, age)
        pose = self.ctx.map_pose(t)
        if pose:
            c, s = math.cos(pose[2]), math.sin(pose[2])
            diff = self.occupied - np.array(pose[:2])
            snap.static_occupied = np.stack([c * diff[:, 0] + s * diff[:, 1], -s * diff[:, 0] + c * diff[:, 1]], 1)
            if static:
                def free(cells, pose=pose, c=c, s=s):
                    gx = pose[0] + c * cells[:, 0] - s * cells[:, 1]
                    gy = pose[1] + s * cells[:, 0] + c * cells[:, 1]
                    ix = np.floor((gx - self.origin[0]) / self.res).astype(int)
                    iy = np.floor((gy - self.origin[1]) / self.res).astype(int)
                    ok = (ix >= 0) & (iy >= 0) & (ix < self.map.shape[1]) & (iy < self.map.shape[0])
                    out = np.zeros(len(cells), bool)
                    v = self.map[iy[ok], ix[ok]]
                    out[ok] = (v >= 0) & (v <= 25)
                    return out
                snap.static_free = free
        return snap

    def local_goal(self, t, reach=1.0):
        """t 이전 Nav2 /plan 의 로봇에 가장 가까운 점부터 reach[m] 지점(로봇 좌표). 0.3 m 미만이면 None."""
        pts = self.ctx.plan(t)
        if not pts or len(pts) < 2:
            return None
        length, target = 0.0, pts[-1]
        for a, b in zip(pts, pts[1:]):
            length += math.dist(a, b)
            if length >= reach:
                target = b
                break
        return None if length < 0.3 else (float(target[0]), float(target[1]))

    def future_path(self, t, spacing=0.25, count=8, horizon=30.0):
        """대조용: t 이후 실제로 간 경로를 0.25 m 간격 자세 8개(이동이 모자라면 있는 만큼)로."""
        now = self.odom(t)
        rows = self.ekf[(self.ekf[:, 0] > t) & (self.ekf[:, 0] <= t + horizon)]
        out, last = [], (0.0, 0.0)
        for _, x, y, yaw in rows:
            p = rel(now, x, y, yaw)
            if math.dist(last, p[:2]) >= spacing:
                out.append(list(p)); last = p[:2]
            if len(out) == count:
                break
        return out

    def plan_path(self, t, spacing=0.25, count=8):
        pts = self.ctx.plan(t)
        if not pts:
            return []
        out, last, acc = [], (0.0, 0.0), 0.0
        for p in pts:
            acc_d = math.dist(last, p)
            if acc_d >= spacing:
                n = int(acc_d // spacing)
                for k in range(1, n + 1):
                    q = (last[0] + (p[0] - last[0]) * k * spacing / acc_d, last[1] + (p[1] - last[1]) * k * spacing / acc_d)
                    prev = out[-1][:2] if out else (0.0, 0.0)
                    out.append([q[0], q[1], math.atan2(q[1] - prev[1], q[0] - prev[0])])
                    if len(out) == count:
                        return out
                last = (out[-1][0], out[-1][1])
        return out
