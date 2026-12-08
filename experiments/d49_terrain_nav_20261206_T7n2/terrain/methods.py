"""[d49 A3] 지면/장애물 판정 후보(모두 CPU, ROS 없음, 주행에 연결하지 않음).

모든 방법은 같은 출력으로 비교한다: 로봇 앞 격자(5 cm 칸)에서 칸마다 HAZARD(장애물·턱) / GROUND(지면 확인) / UNKNOWN(점 부족).
UNKNOWN 은 GROUND 가 아니다. 점이 안 찍힌 칸을 '비었다'고 세지 않는다.

  fixed      : base_footprint 높이 > 2.5 cm (12-05 실차 배포 방식. TF 장착값만)
  fixed_imu  : 위와 같되 IMU 중력 보정 점
  near_plane : 그 장의 가까운 바닥에 맞춘 평면에서의 높이 > 2.5 cm (장착·자세 오차를 장마다 제거)
  line       : 방위(bearing)별로 가까운 곳부터 지면 높이를 이어 가는 선 추적(LiDAR 지면 분할의 line-based 계열 착상)
  cell_step  : 5 cm 칸 높이의 이웃 차(국소 단차) > 1.5 cm 또는 칸 안의 높이 폭 > 1.5 cm
"""
import numpy as np

X0, X1, Y1, CELL = 0.40, 1.80, 0.60, 0.05
NX, NY = int(round((X1 - X0) / CELL)), int(round(2 * Y1 / CELL))
UNKNOWN, GROUND, HAZARD = 0, 1, 2
MIN_PTS = 4
THRESH = 0.025


def index(p):
    i = np.floor((p[:, 0] - X0) / CELL).astype(int)
    j = np.floor((p[:, 1] + Y1) / CELL).astype(int)
    ok = (i >= 0) & (i < NX) & (j >= 0) & (j < NY) & (p[:, 2] < 0.35) & (p[:, 2] > -0.5)
    return ok, i[ok] * NY + j[ok]


def to_grid(p, hazard):
    """점별 위험 표시 → 칸 판정. 위험 점이 MIN_PTS 이상이면 HAZARD, 아니고 점이 MIN_PTS 이상이면 GROUND."""
    ok, k = index(p)
    total = np.bincount(k, minlength=NX * NY)
    bad = np.bincount(k, hazard[ok].astype(float), minlength=NX * NY)
    g = np.where(bad >= MIN_PTS, HAZARD, np.where(total >= MIN_PTS, GROUND, UNKNOWN))
    return g.reshape(NX, NY)


def fixed(p):
    return to_grid(p, p[:, 2] > THRESH)


def near_plane(p, fit):
    """fit = data.near_plane 결과. 맞춤 실패는 '모두 모름'이 아니라 고정 방식으로 되돌린다(위험 표시를 잃지 않게)."""
    if fit is None or fit[1] < 0.6:
        return fixed(p)
    c = fit[0]
    return to_grid(p, p[:, 2] - (p[:, 0] * c[0] + p[:, 1] * c[1] + c[2]) > THRESH)


def line(p, sector_deg=2.0, dr=0.05, step_tol=0.012, max_slope=np.tan(np.radians(8.0))):
    """방위 부채꼴마다 거리 구간(dr)의 낮은 분위수(20 %)를 지면 후보로 삼아 가까운 곳부터 이어 간다.

    지면 인정 조건: |후보 − 직전 지면| ≤ step_tol + max_slope × 거리차. 인정하면 지면 높이를 갱신(경사를 따라감),
    아니면 직전 지면을 유지(턱·상자는 지면에서 튀어나온 것으로 남음). 점의 위험 = 지면보다 THRESH 이상 위.
    약점: 완만하게 시작하는 낮은 물체·가는 선은 지면으로 '흡수'될 수 있다(그래서 시험에 넣는다).
    """
    r = np.hypot(p[:, 0], p[:, 1])
    sec = np.floor(np.degrees(np.arctan2(p[:, 1], p[:, 0])) / sector_deg).astype(int)
    ring = np.floor(r / dr).astype(int)
    key = (sec + 200) * 1000 + ring
    order = np.lexsort((p[:, 2], key))
    k_sorted = key[order]
    starts = np.r_[0, np.flatnonzero(np.diff(k_sorted)) + 1]
    ends = np.r_[starts[1:], len(k_sorted)]
    ground = np.zeros(len(p))
    prev_sec, g, gr = None, 0.0, 0.45
    for a, b in zip(starts, ends):
        s, ri = k_sorted[a] // 1000, k_sorted[a] % 1000
        if s != prev_sec:
            prev_sec, g, gr = s, 0.0, 0.45                       # 몸체 바닥면에서 출발
        rr = (ri + 0.5) * dr
        cand = p[order[a + int(0.2 * (b - a - 1))], 2]
        if b - a >= 3 and abs(cand - g) <= step_tol + max_slope * max(0.0, rr - gr):
            g, gr = cand, rr
        ground[order[a:b]] = g
    return to_grid(p, p[:, 2] - ground > THRESH)


def cell_step(p, step=0.015):
    """칸 높이 통계(중앙값, 10·90 %)만 쓰는 국소 단차 판정. 절대 높이 기준이 없어 경사에 강하고 가장자리에 반응한다.
    약점: 넓고 평평한 낮은 판의 '안쪽'은 이웃과 같아 지면으로 보인다(가장자리가 보여야 한다)."""
    ok, k = index(p)
    z = p[ok, 2]
    order = np.lexsort((z, k))
    k, z = k[order], z[order]
    med = np.full(NX * NY, np.nan)
    spread = np.zeros(NX * NY)
    starts = np.r_[0, np.flatnonzero(np.diff(k)) + 1] if len(k) else []
    ends = np.r_[starts[1:], len(k)] if len(k) else []
    for a, b in zip(starts, ends):
        n = b - a
        if n >= MIN_PTS:
            med[k[a]] = z[a + n // 2]
            spread[k[a]] = z[a + int(0.9 * (n - 1))] - z[a + int(0.1 * (n - 1))]
    m = med.reshape(NX, NY)
    haz = (spread.reshape(NX, NY) > step) & np.isfinite(m)
    for axis in (0, 1):
        for lag in (1, 2):                                       # 바로 옆과 한 칸 건너(무효 칸 하나를 넘어)
            if axis == 0:
                d = m[lag:, :] - m[:-lag, :]
                big = np.abs(np.nan_to_num(d)) > step
                haz[lag:, :] |= big & (d > 0)
                haz[:-lag, :] |= big & (d < 0)
            else:
                d = m[:, lag:] - m[:, :-lag]
                big = np.abs(np.nan_to_num(d)) > step
                haz[:, lag:] |= big & (d > 0)
                haz[:, :-lag] |= big & (d < 0)
    return np.where(haz, HAZARD, np.where(np.isfinite(m), GROUND, UNKNOWN))
