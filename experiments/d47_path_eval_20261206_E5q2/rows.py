"""[d47] 후보 하나를 한 번에 평가해 한 줄(dict)로 만드는 공용 함수. 219 비교·명령 비교·adapter 평가가 같이 쓴다."""
import math
import time

import common as K
import analyze as A44

P = K.P


class Scene:
    """한 관측 시각의 센서·목표 증거. 모든 후보가 같은 Snapshot 을 공유해야 비교가 공정하다."""

    def __init__(self, rec, t, cfg=None):
        self.cfg = cfg or P.Config()
        self.t = t
        self.snap = rec.snapshot(t, self.cfg)
        self.goal = rec.local_goal(t)
        self.scan_old, _ = rec.ctx.bag.scan_points(t)          # B(기존 검사)가 쓰는 점: 보정 없는 최신 scan

    def row(self, w):
        start = time.perf_counter()
        r = P.evaluate(w, self.snap, self.cfg)
        ms = (time.perf_counter() - start) * 1000
        old = A44.describe(w, self.scan_old)
        r['eval_ms'] = round(ms, 2)
        r['old_min_lidar_m'] = old.get('min_lidar_dist_m')
        r['old_near'] = None if self.scan_old is None else 'NEAR_LIDAR' in old['flags']
        end = w[-1] if len(w) else (0, 0, 0)
        r['end'] = [round(float(end[0]), 3), round(float(end[1]), 3), round(math.degrees(float(end[2])), 1)]
        r['goal'] = None if self.goal is None else P.goal_metrics(w, self.goal)
        return r
