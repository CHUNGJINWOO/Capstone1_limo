"""[d49 A4/A5] 국소 고도 격자 + 직선 후보의 주행 가능성 판정(연구 후보. 주행·안전 계층에 연결하지 않는다).

고도 격자(2.5D)
  칸마다 (지면 중앙 높이, 최저, 최고, 관측 거리, 관측 시각)를 둔다. 평균 높이 하나만 두면 칸의 일부를 차지하는 낮은
  물체·전선이 사라지므로 '최고'를 따로 남긴다. 여러 장을 모을 때 중앙·최저는 가장 가까이서 본 관측을 쓰고(오차가
  거리와 함께 커진다), 최고는 가까운 관측들 가운데 큰 값을 남긴다.

판정 원리(직선으로 갈 때)
  - 두 바퀴 자국(y = ±트레드/2)의 높이를 앞으로 따라가며 한 휠베이스 안의 높이 변화(턱·경사)를 본다.
  - 앞·뒤 바퀴 접점을 이은 선 + 최저 지상고가 차체 밑면의 근사다. 그 아래로 지형 최고점이 올라오면 배 걸림.
  - 좌우 바퀴 높이 차 / 트레드 = 횡경사(대각선으로 턱에 접근하면 커진다).
  - 자국이 보이지 않는 구간이 있으면 UNKNOWN. **UNKNOWN 은 FREE 가 아니다.**
  순서: 확실한 위험(NON) > 미관측(UNKNOWN) > 조건부(CONDITIONAL) > 통과(TRAVERSABLE).

수치 근거(모두 보수적 후보값이며 실차 시험으로 확정한 한계가 아니다)
  휠베이스 0.200 · 트레드 0.175 · 최저 지상고 0.024: AgileX LIMO Pro 사용 설명서 표. 바퀴 반지름 0.045: 저장소 URDF.
  제조사 최대 등판 20° 는 안전 한계로 쓰지 않는다.
  flat_step 0.012: 실차 평지 칸 높이 산포 수준 · cond_step 0.027: 12-05 단차(IMU 추정 약 0.023~0.026, 동→서 통과 기록)를
  '조건부'에 넣는 상한 · flat_slope 4° · cond_slope 8°.
"""
from dataclasses import dataclass

import numpy as np

TRAVERSABLE, CONDITIONAL, UNKNOWN, NON_TRAVERSABLE = 'TRAVERSABLE', 'CONDITIONAL', 'UNKNOWN', 'NON_TRAVERSABLE'


@dataclass(frozen=True)
class Limits:
    wheelbase: float = 0.200
    tread: float = 0.175
    clearance: float = 0.024
    wheel_radius: float = 0.045
    flat_step: float = 0.012
    cond_step: float = 0.027
    flat_slope_deg: float = 4.0
    cond_slope_deg: float = 8.0
    under_margin: float = 0.004          # 배 밑 여유가 이보다 작으면 NON
    max_gap_m: float = 0.10              # 바퀴 자국에서 연속 미관측이 이보다 길면 UNKNOWN(그 안의 낙차를 못 본다)
    max_age_s: float = 8.0               # 이보다 오래된 칸은 없는 것으로 본다(움직이는 물체·odom 누적 오차)


class ElevationMap:
    """목표 시각의 로봇 좌표 격자. add() 로 점(그 좌표로 옮긴 것)을 넣는다."""

    def __init__(self, x0=0.0, x1=1.8, y1=0.30, cell=0.025, min_pts=3):
        self.x0, self.y1, self.cell, self.min_pts = x0, y1, cell, min_pts
        self.nx, self.ny = int(round((x1 - x0) / cell)), int(round(2 * y1 / cell))
        n = self.nx * self.ny
        self.med, self.lo, self.hi = (np.full(n, np.nan) for _ in range(3))
        self.rng, self.age = np.full(n, np.inf), np.full(n, np.inf)

    def add(self, p, sensor_range, age):
        """p: N×3(목표 좌표), sensor_range: 점마다 관측 당시 수평 거리, age: 그 장의 나이[s]."""
        i = np.floor((p[:, 0] - self.x0) / self.cell).astype(int)
        j = np.floor((p[:, 1] + self.y1) / self.cell).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny) & (p[:, 2] > -0.4) & (p[:, 2] < 0.30)
        k, z, r = i[ok] * self.ny + j[ok], p[ok, 2], sensor_range[ok]
        order = np.lexsort((z, k))
        k, z, r = k[order], z[order], r[order]
        if not len(k):
            return
        starts = np.r_[0, np.flatnonzero(np.diff(k)) + 1]
        ends = np.r_[starts[1:], len(k)]
        for a, b in zip(starts, ends):
            n = b - a
            if n < self.min_pts:
                continue
            c, dist = k[a], float(np.median(r[a:b]))
            top = z[a + int(0.9 * (n - 1))]
            if dist < self.rng[c]:
                self.med[c], self.lo[c], self.rng[c], self.age[c] = z[a + n // 2], z[a + int(0.1 * (n - 1))], dist, age
            if dist < self.rng[c] * 1.3 + 0.05:
                self.hi[c] = np.nanmax([self.hi[c], top])

    def layer(self, name):
        return getattr(self, name).reshape(self.nx, self.ny)


def classify(m: ElevationMap, start: float, end: float, lim: Limits = Limits()):
    """직진으로 기준점(뒤바퀴·앞바퀴 사이 중앙)이 x∈[start,end] 를 지나는 구간 판정. 반환 dict(class, 근거)."""
    fresh = m.layer('age') <= lim.max_age_s
    med = np.where(fresh, m.layer('med'), np.nan)
    hi = np.where(fresh, m.layer('hi'), np.nan)
    xs = m.x0 + (np.arange(m.nx) + 0.5) * m.cell
    ys = -m.y1 + (np.arange(m.ny) + 0.5) * m.cell
    x_from, x_to = start - lim.wheelbase / 2, end + lim.wheelbase / 2
    rows = (xs >= x_from) & (xs <= x_to)
    tracks, gaps = [], []
    for side in (lim.tread / 2, -lim.tread / 2):
        cols = np.abs(ys - side) <= 0.03
        with np.errstate(all='ignore'):
            h = np.array([np.nan if np.isnan(r).all() else np.nanmedian(r) for r in med[:, cols]])
        run = longest = 0
        for v in h[rows]:
            run = run + 1 if np.isnan(v) else 0
            longest = max(longest, run)
        gaps.append(longest * m.cell)
        tracks.append(h)
    reasons, rank = [], 0
    order = [TRAVERSABLE, CONDITIONAL, UNKNOWN, NON_TRAVERSABLE]

    def mark(level, text):
        nonlocal rank
        rank = max(rank, order.index(level))
        reasons.append(f'{level}: {text}')

    if max(gaps) > lim.max_gap_m:
        mark(UNKNOWN, f'바퀴 자국 미관측 {max(gaps):.2f} m')
    xr = xs[rows]
    span = max(1, int(round(lim.wheelbase / m.cell)))
    step = slope = 0.0
    for h in tracks:
        v = h[rows]
        for lag in range(1, span + 1):                          # 휠베이스 안의 최대 높이 변화
            d = np.abs(v[lag:] - v[:-lag])
            d = d[np.isfinite(d)]
            if len(d):
                step = max(step, float(d.max()))
        known = np.isfinite(v)
        if known.sum() >= span:
            full = np.interp(xr, xr[known], v[known])
            if len(full) > span:
                slope = max(slope, float(np.degrees(np.arctan(np.abs(full[span:] - full[:-span]).max() / lim.wheelbase))))
    cross = np.abs(tracks[0] - tracks[1])[rows]
    roll = float(np.degrees(np.arcsin(min(1.0, np.nanmax(cross) / lim.tread)))) if np.isfinite(cross).any() else float('nan')
    # 배 걸림: 기준점 위치마다 앞·뒤 접점 선 + 지상고 − 지형 최고(바퀴 자국 사이 폭)
    under_cols = np.abs(ys) <= lim.tread / 2 - 0.02
    stack = np.vstack(tracks)
    seen_any = np.isfinite(stack).any(axis=0)
    centre = np.where(seen_any, np.nansum(stack, axis=0) / np.maximum(np.isfinite(stack).sum(axis=0), 1), np.nan) if seen_any.any() else None
    under = float('inf')
    if centre is not None and np.isfinite(centre).sum() >= 2:
        known = np.isfinite(centre)
        ground = np.interp(xs, xs[known], centre[known])
        for c in np.arange(start, end + 1e-9, m.cell):
            rear, front = c - lim.wheelbase / 2, c + lim.wheelbase / 2
            zr, zf = np.interp(rear, xs, ground), np.interp(front, xs, ground)
            mid = (xs > rear + lim.wheel_radius) & (xs < front - lim.wheel_radius)
            top = hi[np.ix_(mid, under_cols)]
            if np.isfinite(top).any():
                line = zr + (zf - zr) * (xs[mid] - rear) / lim.wheelbase + lim.clearance
                with np.errstate(all='ignore'):
                    worst = line - np.array([np.nan if np.isnan(t).all() else np.nanmax(t) for t in top])
                under = min(under, float(np.nanmin(worst)))
    # 차폭 안의 튀어나온 것(바퀴 자국·배 밑 어디든): 지면선보다 cond_step 넘게 높은 칸
    body = np.abs(ys) <= 0.11 + 0.02
    protrude = 0.0
    if centre is not None and np.isfinite(centre).any():
        base_line = np.array([np.nanmedian(centre[max(0, i - span):i + 1]) if np.isfinite(centre[max(0, i - span):i + 1]).any()
                              else np.nan for i in range(m.nx)])
        diff = (hi - base_line[:, None])[np.ix_(rows, body)]
        if np.isfinite(diff).any():
            protrude = float(np.nanmax(diff))
    if protrude > lim.cond_step + 0.003:
        mark(NON_TRAVERSABLE, f'돌출 {protrude * 1000:.0f} mm')
    if step > lim.cond_step:
        mark(NON_TRAVERSABLE, f'높이 변화 {step * 1000:.0f} mm / 휠베이스')
    elif step > lim.flat_step:
        mark(CONDITIONAL, f'높이 변화 {step * 1000:.0f} mm / 휠베이스')
    if slope > lim.cond_slope_deg:
        mark(NON_TRAVERSABLE, f'경사 {slope:.1f}°')
    elif slope > lim.flat_slope_deg:
        mark(CONDITIONAL, f'경사 {slope:.1f}°')
    if under < lim.under_margin:
        mark(NON_TRAVERSABLE, f'배 밑 여유 {under * 1000:.0f} mm')
    if roll > lim.cond_slope_deg:
        mark(NON_TRAVERSABLE, f'횡경사 {roll:.1f}°')
    return {'class': order[rank], 'reasons': reasons, 'max_step_mm': round(step * 1000, 1), 'max_slope_deg': round(slope, 1),
            'max_roll_deg': None if np.isnan(roll) else round(roll, 1), 'under_margin_mm': None if np.isinf(under) else round(under * 1000, 1),
            'max_protrusion_mm': round(protrude * 1000, 1), 'max_track_gap_m': round(max(gaps), 3)}
