"""스캔 평면에서 정지할 때까지 차체가 점유할 수 있는 영역을 검사한다."""

from dataclasses import dataclass
import math

import numpy as np

TAU = 2.0 * math.pi
EPS = 1e-8


@dataclass(frozen=True)
class Trial:
    # 0.38×0.28 m는 기존 후보의 사각형이다. 장착물 포함 실측이나 제동 시험 전용 승인값은 없다.
    half_length: float = 0.19
    half_width: float = 0.14
    # 차체 외곽과 달리, 기존 차체가 실제로 점유한다고 가정하는 시험용 내측 영역이다.
    occupied_half_length: float = 0.16
    occupied_half_width: float = 0.10
    margin: float = 0.015
    range_error: float = 0.015
    max_v: float = 0.15
    max_w: float = 0.50
    reaction: float = 0.24
    linear_brake: float = 0.35
    angular_brake: float = 1.2
    step: float = 0.06
    scan_age: float = 0.25
    odom_age: float = 0.15
    slip_speed: float = 0.01
    max_angle_gap: float = 0.035
    max_samples: int = 2048


@dataclass(frozen=True)
class Window:
    low_v: float
    high_v: float
    low_w: float
    high_w: float

    def valid(self, trial):
        return (
            math.isfinite(self.low_v) and math.isfinite(self.high_v)
            and math.isfinite(self.low_w) and math.isfinite(self.high_w)
            and -trial.max_v <= self.low_v <= self.high_v <= trial.max_v
            and -trial.max_w <= self.low_w <= self.high_w <= trial.max_w
        )

    def contains(self, v, w):
        return self.low_v <= v <= self.high_v and self.low_w <= w <= self.high_w


@dataclass(frozen=True)
class Rectangle:
    x: float
    y: float
    yaw: float
    half_x: float
    half_y: float


@dataclass(frozen=True)
class Rays:
    ranges: np.ndarray
    measured: np.ndarray
    angles: np.ndarray
    cell_half_width: float
    near_limit: float
    known_count: int


def prepare_scan(values, angle_min, angle_max, delta, near, far, trial):
    """실제 빔의 각도 셀과 시야 밖 빈 셀을 같은 배열로 다룬다."""
    n = len(values)
    if n < 2 or n > trial.max_samples:
        return None
    if not all(map(math.isfinite, (angle_min, angle_max, delta, near, far))):
        return None
    step = abs(delta)
    span = step * (n - 1)
    # LaserScan 구현에 따라 angle_max가 포함 끝점 또는 반올림된 설정각이다.
    if not (
        1e-4 <= step <= trial.max_angle_gap and -TAU <= angle_min <= TAU
        and -TAU <= angle_max <= TAU and abs(angle_max - (angle_min + delta * (n - 1))) <= step
        and span <= TAU + 1e-5 and 0 < near < far <= 100.0
    ):
        return None

    measured_ranges = np.asarray(values, dtype=np.float64)
    if delta < 0:
        angle_min += delta * (n - 1)
        measured_ranges = measured_ranges[::-1]
    # 360° 스캔의 처음과 끝이 같으면, 두 측정 중 확실하게 더 보수적인 값을 사용한다.
    if span >= TAU - 1e-5:
        first, last = measured_ranges[0], measured_ranges[-1]
        first_known = math.isfinite(first) and near <= first < far
        last_known = math.isfinite(last) and near <= last < far
        measured_ranges = measured_ranges[:-1].copy()
        measured_ranges[0] = min(first, last) if first_known and last_known else np.nan
    n = len(measured_ranges)
    seam = TAU - step * (n - 1)
    # ROS 각도 메타데이터는 float32다. 반올림으로 이음새 간격만 아주 조금 커진 경우
    # 가짜 미관측 셀을 추가하지 않고, 보수적으로 셀 반각 자체를 그 차이만큼 늘린다.
    intervals = max(1, math.ceil((seam - 1e-5) / step))
    cell_half_width = max(step, seam / intervals) / 2.0
    if n + intervals - 1 > trial.max_samples:
        return None
    sampled = angle_min + step * np.arange(n)
    blind = sampled[-1] + (seam / intervals) * np.arange(1, intervals)
    angles = np.concatenate((sampled, blind))
    ranges = np.concatenate((measured_ranges, np.full(len(blind), np.nan)))
    # 현장 드라이버의 0, 비정상 표본, Inf, range_max는 관측 증거로 쓰지 않는다.
    known = np.isfinite(ranges) & (ranges >= near) & (ranges < far)
    return Rays(ranges, known, angles, cell_half_width, near, int(np.count_nonzero(known)))


def _product(a, b, c, d):
    products = (a * c, a * d, b * c, b * d)
    return min(products), max(products)


def _angle_limits(start, end, fn, peak_offset):
    low, high = sorted((fn(start), fn(end)))
    first = math.ceil((start - peak_offset) / math.pi)
    last = math.floor((end - peak_offset) / math.pi)
    for index in range(first, last + 1):
        if index % 2 == 0:
            high = 1.0
        else:
            low = -1.0
    return low, high


def sweep(window, odom_v, odom_w, trial):
    """반응 구간과 별도 선속도·각속도 제동을 포함하는 연속 시간 점유 포락선을 만든다."""
    vmin, vmax = min(0, odom_v, window.low_v), max(0, odom_v, window.high_v)
    wmin, wmax = min(0, odom_w, window.low_w), max(0, odom_w, window.high_w)
    v = max(-vmin, vmax)
    w = max(-wmin, wmax)
    horizon = trial.reaction + max(v / trial.linear_brake, w / trial.angular_brake)
    body = Rectangle(0.0, 0.0, 0.0, trial.half_length, trial.half_width)
    radius = math.hypot(body.half_x, body.half_y)
    reach = radius + (v + trial.slip_speed) * horizon
    # 스캔 첫 빔~명령 적용의 자세 차이를 상한으로 반영한다. 별도 odom deskew 없이 보수적인 거리다.
    base_pad = trial.margin + (trial.max_v + trial.slip_speed + trial.max_w * reach) * trial.scan_age
    rectangles = []
    x0 = x1 = y0 = y1 = a0 = a1 = 0.0
    for index in range(math.ceil(horizon / trial.step)):
        t = index * trial.step
        dt = min(trial.step, horizon - t)
        since_brake = max(0.0, t - trial.reaction)
        # 구간 시작 속도 상한으로 적분하므로 중간 자세와 선·각속도 감속률 차이도 포함한다.
        vl = min(0.0, vmin + trial.linear_brake * since_brake)
        vh = max(0.0, vmax - trial.linear_brake * since_brake)
        al = a0 + dt * min(0.0, wmin + trial.angular_brake * since_brake)
        ah = a1 + dt * max(0.0, wmax - trial.angular_brake * since_brake)
        vx0, vx1 = _product(vl, vh, *_angle_limits(al, ah, math.cos, 0.0))
        vy0, vy1 = _product(vl, vh, *_angle_limits(al, ah, math.sin, math.pi / 2))
        x0, x1 = x0 + dt * vx0, x1 + dt * vx1
        y0, y1 = y0 + dt * vy0, y1 + dt * vy1
        a0, a1 = al, ah
        yaw = (a0 + a1) / 2
        ux, uy = (x1 - x0) / 2, (y1 - y0) / 2
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        yaw_pad = 2 * radius * math.sin(min(math.pi, (a1 - a0) / 2) / 2)
        pad = base_pad + yaw_pad + trial.slip_speed * (t + dt)
        rectangles.append(
            Rectangle((x0 + x1) / 2, (y0 + y1) / 2, yaw,
                      body.half_x + pad + c * ux + s * uy, body.half_y + pad + s * ux + c * uy)
        )
    return body, rectangles


def _ray_intervals(box, origin, directions, pad):
    """평면 직사각형에 들어가고 나가는 빔 거리[m]를 slab 교차로 계산한다."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    x, y = origin[0] - box.x, origin[1] - box.y
    tx, ty = c * x + s * y, -s * x + c * y
    dx, dy = directions
    dx, dy = c * dx + s * dy, -s * dx + c * dy
    lower = np.zeros_like(dx)
    upper = np.full_like(dx, np.inf)
    for p, d, half in ((tx, dx, box.half_x + pad), (ty, dy, box.half_y + pad)):
        if half <= 0:
            return lower, np.full_like(dx, -np.inf)
        parallel = np.abs(d) < EPS
        divisor = np.where(parallel, 1.0, d)
        a, b = (-half - p) / divisor, (half - p) / divisor
        lower = np.maximum(lower, np.where(parallel, 0.0, np.minimum(a, b)))
        upper = np.minimum(upper, np.where(parallel, np.inf if abs(p) <= half else -np.inf,
                                          np.maximum(a, b)))
    return lower, upper


def assess(rays, laser, window, odom_v, odom_w, trial):
    # laser는 base_footprint 기준 (x[m], y[m], yaw[rad])이다. 구멍과 범위 밖 영역은 UNKNOWN으로 둔다.
    if rays is None or not rays.known_count:
        return "SCAN_INVALID"
    x, y, yaw = laser
    if abs(x) >= trial.half_length or abs(y) >= trial.half_width:
        return "TF_INVALID"
    _, all_boxes = sweep(window, odom_v, odom_w, trial)
    occupied = Rectangle(0.0, 0.0, 0.0, trial.occupied_half_length, trial.occupied_half_width)
    bound = max(math.hypot(box.x - x, box.y - y) + math.hypot(box.half_x, box.half_y)
                for box in all_boxes)
    # 셀 가장자리 각도 오차는 빔과 점 사이 원호의 chord 상한으로 변환한다.
    angular_pad = 2.0 * bound * math.sin(rays.cell_half_width / 2.0)
    directions = np.cos(rays.angles + yaw), np.sin(rays.angles + yaw)
    _, body_exit = _ray_intervals(occupied, (x, y), directions, -angular_pad)
    unknown = False
    for box in all_boxes:
        near, far = _ray_intervals(box, (x, y), directions, angular_pad)
        intersects = near <= far
        # 레이저 반환값이 불확실 반경을 고려한 점유 영역에 닿으면 즉시 차단한다.
        if np.any(intersects & rays.measured & (rays.ranges + trial.range_error >= near)
                  & (rays.ranges - trial.range_error <= far)):
            return "OBSTACLE"
        exterior = np.maximum(near, np.maximum(body_exit, 0.0))
        needed = intersects & (far > exterior + EPS)
        observed = rays.measured & (rays.ranges - trial.range_error > far)
        observed &= exterior >= rays.near_limit + trial.range_error
        unknown |= bool(np.any(needed & ~observed))
    return "COVERAGE_UNKNOWN" if unknown else "CLEAR"
