"""저장 지도에서 맵핑을 이어가기 **전**의 위치 정합 확인(ROS 없음). 판정만 하며 위치를 설정하거나 주행·맵핑을 시작하지 않는다.

[맵핑 재개 후보 절차 — 어느 단계도 자동으로 다음으로 넘어가지 않는다]
  1. restore1 격리 복구 검증(GRAPH_RESTORE_VERIFIED 또는 검토) + 위치추정 의심 단서 검토
  2. 새 Central 세션에서 정지 상태 로봇. 운영자가 지도 위의 대략 자세를 지정
  3. **이 모듈**: 현재 LiDAR 스캔과 저장 지도를 그 자세 주변에서 대조 → 일치 / 어긋남 / 모호 / 근거 부족
  4. 운영자 확인 → slam_toolbox deserialize_map(START_AT_GIVEN_POSE, 확인한 자세), mapping 모드 (런타임 미검증)
  5. 갱신된 지도와 저장 지도의 겹치는 칸 대조(map_restore_core.agreement) → 그 뒤에야 새 주행 승인을 별도로 받는다
  이 모듈의 '일치'는 3번의 근거일 뿐이며 4·5를 대신하지 않는다.

[원리]
  각 LiDAR 광선의 끝점을 후보 자세로 지도에 옮겨, 점유 칸 근처(±hit_tol 칸)면 '맞음', 자유 칸이면 '틀림', 미지/지도 밖은 '모름'.
  광선이 끝점에 닿기 전에 점유 칸을 지나가면 '관통'(벽을 뚫고 보았다는 뜻 → 자세가 틀렸다는 강한 근거).
  후보 자세 주변을 격자 탐색해 가장 좋은 자세를 찾고, 멀리 떨어진 다른 자세가 비슷한 점수면 '모호'(대칭 복도 등).

좌표: map [m, rad]. 지도: map_checkpoint_core.Grid와 같은 배열 규칙(행 0이 y 최소). 스캔: 각도는 로봇 x축 기준, LiDAR는 x로 laser_x 앞.
문턱값은 합성 시험에서 정한 후보 값이다(실내 실측 미검증).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

CONSISTENT, MISALIGNED, AMBIGUOUS, INSUFFICIENT = 'ALIGNMENT_CONSISTENT', 'MISALIGNED', 'AMBIGUOUS', 'INSUFFICIENT'


@dataclass(frozen=True)
class AlignParams:
    laser_x: float = 0.103            # base_footprint에서 LiDAR 앞 거리 [m]
    max_range: float = 8.0
    min_range: float = 0.12
    hit_tol_cells: int = 1            # 끝점이 점유 칸에서 이 칸 수 이내면 맞음
    ray_margin_m: float = 0.15        # 끝점 앞 이만큼은 관통 검사에서 제외(벽 두께·잡음)
    search_xy_m: float = 0.3
    step_xy_m: float = 0.05
    search_yaw_rad: float = math.radians(15)
    step_yaw_rad: float = math.radians(1.5)
    min_known_fraction: float = 0.5   # 끝점 중 지도에서 알 수 있는 비율
    min_hit_fraction: float = 0.75    # 알려진 끝점 중 맞음 비율
    max_through_fraction: float = 0.05
    min_beams: int = 60
    ambiguity_ratio: float = 0.95     # 다른 자세의 점수가 최고점의 이 비율 이상이면 모호
    ambiguity_xy_m: float = 0.25
    ambiguity_yaw_rad: float = math.radians(8)


def dilate(mask: np.ndarray, r: int) -> np.ndarray:
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            shifted = np.zeros_like(mask)
            ys, xs = slice(max(dy, 0), mask.shape[0] + min(dy, 0)), slice(max(dx, 0), mask.shape[1] + min(dx, 0))
            yd, xd = slice(max(-dy, 0), mask.shape[0] + min(-dy, 0)), slice(max(-dx, 0), mask.shape[1] + min(-dx, 0))
            shifted[ys, xs] = mask[yd, xd]
            out |= shifted
    return out


class Matcher:
    def __init__(self, classes: np.ndarray, resolution: float, origin, ranges, angle_min, angle_increment, p: AlignParams = AlignParams()):
        self.classes, self.res, self.origin, self.p = np.asarray(classes), float(resolution), (float(origin[0]), float(origin[1])), p
        r = np.asarray(ranges, dtype=float)
        a = angle_min + angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= p.min_range) & (r <= p.max_range)
        self.r, self.a = r[ok], a[ok]
        self.near_occ = dilate(self.classes == 1, p.hit_tol_cells)
        self.occ = self.classes == 1
        n = int(math.ceil(p.max_range / (self.res * 0.8)))
        self.samples = np.arange(1, n + 1) * self.res * 0.8          # 광선 위 검사 거리 [m]

    def lookup(self, x, y):
        i = np.floor((x - self.origin[0]) / self.res).astype(int)
        j = np.floor((y - self.origin[1]) / self.res).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < self.classes.shape[1]) & (j < self.classes.shape[0])
        return i, j, inside

    def score(self, pose, through: bool = True):
        x, y, yaw = pose
        lx, ly = x + self.p.laser_x * math.cos(yaw), y + self.p.laser_x * math.sin(yaw)
        ang = self.a + yaw
        ex, ey = lx + self.r * np.cos(ang), ly + self.r * np.sin(ang)
        i, j, inside = self.lookup(ex, ey)
        cls = np.full(len(self.r), -1, dtype=np.int8)
        near = np.zeros(len(self.r), dtype=bool)
        cls[inside] = self.classes[j[inside], i[inside]]
        near[inside] = self.near_occ[j[inside], i[inside]]
        hit = near
        known = hit | (cls != -1)
        out = {'beams': int(len(self.r)), 'known_fraction': float(known.mean()) if len(self.r) else 0.0,
               'hit_fraction': float(hit.sum() / known.sum()) if known.any() else 0.0}
        if through and len(self.r):
            d = self.samples[None, :]
            limit = (self.r - self.p.ray_margin_m)[:, None]
            use = d < limit
            px = lx + d * np.cos(ang)[:, None]
            py = ly + d * np.sin(ang)[:, None]
            pi, pj, pin = self.lookup(px, py)
            blocked = np.zeros(pin.shape, dtype=bool)
            blocked[pin] = self.occ[pj[pin], pi[pin]]
            out['through_fraction'] = float((blocked & use).any(axis=1).mean())
        out['score'] = out['hit_fraction'] * out['known_fraction'] * (1.0 - out.get('through_fraction', 0.0))
        return out


def check_alignment(matcher: Matcher, guess) -> dict:
    """guess (x, y, yaw) 주변 탐색 → {verdict, best_pose, scores, alternatives}. 결과가 '일치'여도 운영자 확인이 필요하다."""
    p = matcher.p
    result = {'verdict': INSUFFICIENT, 'guess': [float(v) for v in guess], 'best_pose': None, 'scores': None, 'alternative': None,
              'operator_confirmation_required': True, 'sets_pose': False}
    if len(matcher.r) < p.min_beams or not np.isfinite(guess).all():
        result['reason'] = 'TOO_FEW_BEAMS_OR_BAD_GUESS'
        return result
    n_xy, n_yaw = int(round(p.search_xy_m / p.step_xy_m)), int(round(p.search_yaw_rad / p.step_yaw_rad))
    candidates = []
    for k in range(-n_yaw, n_yaw + 1):
        for ix in range(-n_xy, n_xy + 1):
            for iy in range(-n_xy, n_xy + 1):
                pose = (guess[0] + ix * p.step_xy_m, guess[1] + iy * p.step_xy_m, guess[2] + k * p.step_yaw_rad)
                candidates.append((matcher.score(pose, through=False)['score'], pose))
    candidates.sort(key=lambda c: -c[0])
    top = [(matcher.score(pose)['score'], pose) for _, pose in candidates[:60]]    # 상위 후보만 관통까지 계산
    top.sort(key=lambda c: -c[0])
    best_score, best = top[0]
    scores = matcher.score(best)
    result.update(best_pose=[round(float(v), 4) for v in best], scores={k: round(v, 4) if isinstance(v, float) else v
                                                                      for k, v in scores.items()})
    far = [(s, q) for s, q in top[1:] if math.hypot(q[0] - best[0], q[1] - best[1]) >= p.ambiguity_xy_m
           or abs(math.atan2(math.sin(q[2] - best[2]), math.cos(q[2] - best[2]))) >= p.ambiguity_yaw_rad]
    # 상위 60개가 모두 가까우면 떨어진 후보를 전체 목록에서 다시 찾는다
    if not far:
        for _, q in candidates[60:]:
            if math.hypot(q[0] - best[0], q[1] - best[1]) >= p.ambiguity_xy_m \
                    or abs(math.atan2(math.sin(q[2] - best[2]), math.cos(q[2] - best[2]))) >= p.ambiguity_yaw_rad:
                far = [(matcher.score(q)['score'], q)]
                break
    alt = max(far, default=(0.0, None))
    if alt[1] is not None:
        result['alternative'] = {'pose': [round(float(v), 4) for v in alt[1]], 'score': round(alt[0], 4)}
    edge = (abs(best[0] - guess[0]) >= p.search_xy_m - 1e-9 or abs(best[1] - guess[1]) >= p.search_xy_m - 1e-9
            or abs(best[2] - guess[2]) >= p.search_yaw_rad - 1e-9)
    if scores['known_fraction'] < p.min_known_fraction:
        result['reason'] = 'MAP_MOSTLY_UNKNOWN_AT_POSE'
    elif scores['hit_fraction'] < p.min_hit_fraction or scores.get('through_fraction', 1.0) > p.max_through_fraction:
        result.update(verdict=MISALIGNED, reason='LOW_HIT_OR_THROUGH_WALL')
    elif alt[1] is not None and alt[0] >= p.ambiguity_ratio * best_score:
        result.update(verdict=AMBIGUOUS, reason='SIMILAR_SCORE_ELSEWHERE')
    elif edge:
        result.update(verdict=MISALIGNED, reason='BEST_AT_SEARCH_EDGE')
    else:
        result.update(verdict=CONSISTENT, reason='OK')
    return result
