"""진행 통로의 높이 단면으로 경사로·계단·단·낙하를 구분한다(ROS 없음). 연구용 정보 출력 — cost를 바꾸지 않는다.

구분 근거: 경사로는 '평지 뒤 한 기울기'의 꺾인 직선에 잘 맞고, 계단은 평평한 단과 그 사이의 불연속이 있다.
아랫단이 보이지 않는 내려가는 지형은 계단·낭떠러지·유리를 가를 정보가 없으므로 DOWN_UNRESOLVED 로 둔다.
어느 쪽도 설명하지 못하면 UNDETERMINED 다. **형상 이름은 통행 허가가 아니다.**
"""
from __future__ import annotations

import math

import numpy as np

import analyze as A

FLAT, FLAT_THEN_UNKNOWN, RAMP_UP, RAMP_DOWN, STAIRS_UP, STAIRS_DOWN, STEP_UP, STEP_DOWN, OBSTACLE, DOWN_UNRESOLVED, UNDETERMINED = (
    'FLAT', 'FLAT_THEN_UNKNOWN', 'RAMP_UP', 'RAMP_DOWN', 'STAIRS_UP', 'STAIRS_DOWN', 'STEP_UP', 'STEP_DOWN', 'OBSTACLE',
    'DOWN_UNRESOLVED', 'UNDETERMINED')

FLAT_M = 0.015          # 바닥으로 보는 높이 폭(표면 검증의 surf_tol 과 같다)
JUMP_M = 0.022          # 단 사이 높이 차로 보는 최소값
RAMP_RMS_M = 0.008      # 경사 모형의 잔차 상한(실차 정지 바닥의 칸 산포보다 큰 값)
RAMP_MIN_DEG = 3.0
RAMP_MAX_HAZARD_CELLS = 2   # 지면 추적·표면 검증이 불연속을 본 칸이 통로에 이보다 많으면 경사로라 부르지 않는다


def lane_profile(r, p: A.Params, floor_z=0.0, half_width=0.19, max_gap_m=0.15):
    """(x, 높이) — 첫 관측 행부터 max_gap 이상의 빈 구간 전까지. 둘째 값: 그 뒤가 관측되지 않았는가."""
    xs, ys = A.cell_centers(p)
    lane = np.abs(ys) <= half_width
    z = r['z'][:, lane]
    cls = r['cls'][:, lane]
    prof, last = [], None
    gap_rows = int(round(max_gap_m / p.cell))
    for i in range(len(xs)):
        v = z[i][np.isfinite(z[i])]
        if len(v) < 3:
            if last is not None and i - last > gap_rows:
                break
            continue
        prof.append((float(xs[i]), float(np.median(v)) - floor_z, float(np.percentile(v, 90) - np.percentile(v, 10))))
        last = i
    see_below = bool(np.isin(cls, (A.SEE_BELOW,)).sum() >= 3)
    ended_early = last is None or last < len(xs) - gap_rows - 1
    return np.array(prof).reshape(-1, 3), see_below, ended_early


def ramp_fit(x, h):
    """h = 0 (x < x0), s·(x − x0) (x ≥ x0). 가장 잘 맞는 (rms, x0, s). x0는 첫 관측보다 앞일 수도 있다(이미 경사 위)."""
    best = (np.inf, None, 0.0)
    for x0 in np.concatenate(([x[0] - 0.4, x[0] - 0.2], x[:-2])):
        t = np.maximum(0.0, x - x0)
        den = float(t @ t)
        if den <= 0:
            continue
        s = float(t @ h) / den
        rms = float(np.sqrt(np.mean((h - s * t) ** 2)))
        if rms < best[0]:
            best = (rms, float(x0), s)
    return best


def plateaus(x, h):
    """높이가 이어지는 구간으로 나눈다: [(시작 x, 끝 x, 중앙 높이, 행 수, 구간 기울기)]."""
    segs, cur = [], [0]
    for k in range(1, len(x)):
        if abs(h[k] - np.median(h[cur])) > FLAT_M:
            segs.append(cur)
            cur = [k]
        else:
            cur.append(k)
    segs.append(cur)
    out = []
    for s in segs:
        if len(s) >= 2:
            slope = float(np.polyfit(x[s], h[s], 1)[0])
            out.append((float(x[s[0]]), float(x[s[-1]]), float(np.median(h[s])), len(s), slope))
    return out


def classify(r, p: A.Params = A.Params(), floor_z=0.0):
    if not r.get('ok'):
        return {'shape': UNDETERMINED, 'reason': r.get('reason')}
    prof, see_below, ended = lane_profile(r, p, floor_z)
    if len(prof) < 5:
        return {'shape': UNDETERMINED, 'reason': 'PROFILE_TOO_SHORT'}
    x, h = prof[:, 0], prof[:, 1]
    out = {'rows': int(len(x)), 'x_range': [round(float(x[0]), 3), round(float(x[-1]), 3)], 'see_below': see_below, 'ended_early': ended}
    xs_, ys_ = A.cell_centers(p)
    lane_cls = r['cls'][np.ix_(xs_ <= x[-1] + p.cell, np.abs(ys_) <= 0.19)]
    hazards = int(np.isin(lane_cls, A.HAZARD + (A.DETACHED,)).sum())
    out['lane_hazard_cells'] = hazards
    rms, x0, s = ramp_fit(x, h)
    angle = math.degrees(math.atan(s))
    out.update(ramp_rms_m=round(rms, 4), ramp_deg=round(angle, 2))
    flats = [f for f in plateaus(x, h) if abs(f[4]) < math.tan(math.radians(RAMP_MIN_DEG))]
    levels = []
    for f in flats:
        if levels and abs(f[2] - levels[-1]) < JUMP_M:
            continue
        levels.append(f[2])
    out['levels_m'] = [round(float(v), 3) for v in levels]
    if np.max(np.abs(h)) <= FLAT_M:
        # 평평하게 보인 구간 뒤가 관측되지 않았으면 '평지'라 하지 않는다(내려가는 지형은 안 보여서 사라진다)
        out['shape'] = DOWN_UNRESOLVED if see_below else FLAT_THEN_UNKNOWN if ended else FLAT
        return out
    # 불연속: 이웃 행 사이의 높이 변화가 경사 모형이 설명하는 것보다 크게 튀는가
    dx, dh = np.diff(x), np.diff(h)
    jumps = dh[np.abs(dh - np.where(x[1:] > (x0 or 0), s, 0.0) * dx) > JUMP_M]
    ramp_ok = rms <= RAMP_RMS_M and abs(angle) >= RAMP_MIN_DEG and len(jumps) == 0 and hazards <= RAMP_MAX_HAZARD_CELLS
    steps = np.diff(levels) if len(levels) >= 2 else np.array([])
    ups, downs = int((steps >= JUMP_M).sum()), int((steps <= -JUMP_M).sum())
    if ramp_ok and ups + downs < 2:
        out['shape'] = RAMP_UP if s > 0 else RAMP_DOWN
    elif see_below and h.min() < -FLAT_M and downs < 2:
        out['shape'] = DOWN_UNRESOLVED
    elif ups >= 2 and downs == 0:
        out['shape'] = STAIRS_UP
    elif downs >= 2 and ups == 0:
        out['shape'] = STAIRS_DOWN
    elif ups >= 1 and downs >= 1:
        out['shape'] = OBSTACLE if abs(levels[-1] - levels[0]) < JUMP_M else UNDETERMINED
    elif ups == 1:
        out['shape'] = STEP_UP
    elif downs == 1:
        out['shape'] = STEP_DOWN
    elif see_below or (h[-1] < -FLAT_M and ended):
        out['shape'] = DOWN_UNRESOLVED
    elif h.max() > JUMP_M and abs(h[-1]) <= FLAT_M:
        out['shape'] = OBSTACLE
    else:
        out['shape'] = UNDETERMINED
    return out
