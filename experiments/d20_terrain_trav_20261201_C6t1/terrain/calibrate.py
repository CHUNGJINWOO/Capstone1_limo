"""바닥 평면 기반 카메라 장착 보정 추정(ROS 없음). 연구용 — 결과를 TF·주행에 자동 적용하지 않는다.

추정하는 것: 카메라 광학 중심의 바닥 위 높이 h, 장착 pitch(+ 아래)·roll. **x, y, yaw는 바닥 평면만으로 정할 수 없어 추정하지 않는다.**
기준값(사용자 실측, 2026-12-01 전달): 높이 0.18~0.20 m, 초기 0.19 m. 추정은 이 범위로 제한하지 않고, 벗어나면 알린다.

원리: 광학 좌표의 점에서 RANSAC으로 평면 n·p + h = 0 (n = 바닥의 위쪽 법선, 단위, h > 0)을 맞춘다. h가 광학 중심의 높이다.
  roll·pitch는 '로봇 몸체의 위'가 있어야 장착 각도가 된다: 몸체가 바닥에 평행하게 서 있다(정지·평지)는 전제에서 n 자체가 몸체의 위다.
  IMU 중력(up_imu, base 좌표)이 있으면 바닥이 수평인지 따로 확인한다: 장착 보정(공칭/저장값)으로 옮긴 바닥 법선과 up_imu 의 각.
  IMU가 없으면 '바닥이 수평'인지, '몸체가 바닥과 평행'한지만 가정하게 되며 결과에 표시한다.
Depth 거리 척도 오차(예: 0.91배)는 평면 모양을 바꾸지 않고 h만 같은 비율로 줄인다 → 바닥만으로는 높이 오차와 구분할 수 없다.
  실측 높이와의 비 h_est / h_measured 는 '척도 오차일 수도, TF·실측 오차일 수도 있는 값'으로만 보고한다.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

# optical(x 오른쪽, y 아래, z 앞) → 수평 정면일 때의 base(x 앞, y 왼쪽, z 위)
OPT_TO_LEVEL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


@dataclass(frozen=True)
class CalParams:
    measured_height: float = 0.19
    measured_min: float = 0.18
    measured_max: float = 0.20
    near_clip: float = 0.25
    far_clip: float = 1.8
    lower_image_from: float = 0.55      # 영상 아래쪽(이 비율 아래 행)만 바닥 후보
    stride: int = 4
    ransac_iters: int = 200
    inlier_m: float = 0.008
    min_points: int = 1500
    min_inlier_frac: float = 0.60
    max_rms_m: float = 0.006
    min_x_extent: float = 0.30          # 바닥 점이 앞뒤로 퍼진 폭: 좁으면 pitch가 정해지지 않는다
    min_y_extent: float = 0.25          # 좌우 폭: 좁으면 roll이 정해지지 않는다
    max_pitch_deg: float = 20.0
    max_roll_deg: float = 10.0
    min_frames: int = 20
    max_height_std: float = 0.004
    max_angle_std_deg: float = 0.35
    min_accept_frac: float = 0.7
    max_floor_gravity_deg: float = 1.0  # 바닥 법선과 중력의 차가 이보다 크면 '바닥이 수평이 아니거나 보정이 틀림'
    max_height_dev: float = 0.03        # 기준 실측값과의 차가 이보다 크면 자동 채택하지 않음(보고만)
    max_nominal_angle_dev_deg: float = 5.0
    max_verified_height_dev: float = 0.008


def angles_from_normal(n):
    """optical 좌표의 바닥 위쪽 법선 → (pitch_down, roll) [rad]. geometry.optical_to_base(pitch, roll, 0) 의 역.

    optical_to_base = Ry(pitch)·Rx(roll)·OPT_TO_LEVEL 이고 바닥 법선의 base 표현이 (0,0,1)이려면
    n_level = OPT_TO_LEVEL·n = Rx(-roll)·Ry(-pitch)·z = (-sin p, sin r·cos p, cos r·cos p)."""
    v = OPT_TO_LEVEL @ np.asarray(n, float)
    v /= np.linalg.norm(v)
    return -math.asin(max(-1.0, min(1.0, float(v[0])))), math.atan2(float(v[1]), float(v[2]))


def floor_points(depth, intr, p: CalParams):
    h, w = depth.shape
    v0 = int(h * p.lower_image_from)
    d = depth[v0::p.stride, ::p.stride]
    v, u = np.mgrid[v0:h:p.stride, 0:w:p.stride]
    ok = np.isfinite(d) & (d >= p.near_clip) & (d <= p.far_clip)
    z = d[ok]
    pts = np.stack(((u[ok] - intr['cx']) / intr['fx'] * z, (v[ok] - intr['cy']) / intr['fy'] * z, z), 1)
    return pts, int(ok.size)


def ransac_plane(pts, p: CalParams, rng):
    """optical 점 → (n, h, inlier mask). n·p + h = 0, h > 0 (카메라가 평면 위). 후보 법선은 '대략 위'(optical -y)만 받는다."""
    n_pts = len(pts)
    sample = pts[rng.choice(n_pts, min(n_pts, 1500), replace=False)]
    idx = rng.integers(0, len(sample), (p.ransac_iters, 3))
    a, b, c = sample[idx[:, 0]], sample[idx[:, 1]], sample[idx[:, 2]]
    n = np.cross(b - a, c - a)
    norm = np.linalg.norm(n, axis=1)
    keep = norm > 1e-6
    n, a = n[keep] / norm[keep][:, None], a[keep]
    flip = n[:, 1] > 0
    n[flip] = -n[flip]
    h = -(n * a).sum(1)
    tilt = np.degrees(np.arccos(np.clip(-n[:, 1], -1, 1)))
    cand = (h > 0.03) & (h < 1.0) & (tilt < max(p.max_pitch_deg, p.max_roll_deg) + 5)
    if not cand.any():
        return None
    n, h = n[cand], h[cand]
    score = (np.abs(sample @ n.T + h) < p.inlier_m).sum(0)
    k = int(np.argmax(score))
    best_n, best_h = n[k], h[k]
    for _ in range(3):                                          # inlier 최소제곱 재적합
        inl = np.abs(pts @ best_n + best_h) < p.inlier_m
        if inl.sum() < 3:
            return None
        q = pts[inl]
        mean = q.mean(0)
        cov = (q - mean).T @ (q - mean)
        best_n = np.linalg.eigh(cov)[1][:, 0]
        if best_n[1] > 0:
            best_n = -best_n
        best_h = -float(best_n @ mean)
    inl = np.abs(pts @ best_n + best_h) < p.inlier_m
    return best_n, float(best_h), inl


def estimate_frame(depth, intr, p: CalParams = CalParams(), rng=None):
    """한 프레임 → dict(ok, reason, height, pitch, roll, rms, inlier_frac, x_extent, y_extent, normal)."""
    rng = rng or np.random.default_rng(0)
    pts, total = floor_points(depth, intr, p)
    out = {'ok': False, 'reason': 'FEW_POINTS', 'points': int(len(pts)), 'valid_frac': round(len(pts) / max(total, 1), 3)}
    if len(pts) < p.min_points:
        return out
    fit = ransac_plane(pts, p, rng)
    if fit is None:
        out['reason'] = 'NO_PLANE'
        return out
    n, h, inl = fit
    q = pts[inl]
    res = q @ n + h
    pitch, roll = angles_from_normal(n)
    lvl = q @ OPT_TO_LEVEL.T
    xe = float(np.percentile(lvl[:, 0], 95) - np.percentile(lvl[:, 0], 5))
    ye = float(np.percentile(lvl[:, 1], 95) - np.percentile(lvl[:, 1], 5))
    # 평면 바깥 점의 부호: 바닥보다 낮은 점이 많으면 '고른 평면'이 바닥이 아닐 수 있다(상자 윗면·계단 디딤판을 고른 경우)
    signed = pts @ n + h
    below = float((signed < -3 * p.inlier_m).mean())
    out.update(height=h, pitch=pitch, roll=roll, rms=float(np.sqrt(np.mean(res ** 2))), inlier_frac=float(inl.mean()),
               below_frac=below, above_frac=float((signed > 3 * p.inlier_m).mean()), x_extent=xe, y_extent=ye, normal=n.tolist())
    for bad, why in ((out['inlier_frac'] < p.min_inlier_frac, 'LOW_INLIER_FRACTION'), (out['rms'] > p.max_rms_m, 'HIGH_RESIDUAL'),
                     (xe < p.min_x_extent, 'NARROW_X_EXTENT'), (ye < p.min_y_extent, 'NARROW_Y_EXTENT'),
                     (abs(math.degrees(pitch)) > p.max_pitch_deg, 'PITCH_OUT_OF_RANGE'),
                     (abs(math.degrees(roll)) > p.max_roll_deg, 'ROLL_OUT_OF_RANGE'), (below > 0.02, 'POINTS_BELOW_PLANE')):
        if bad:
            out['reason'] = why
            return out
    # 국소 평면 일관성: 가까운 절반과 먼 절반의 평면이 같아야 한다(평지→경사·계단 시작이 섞이면 거부)
    order = np.argsort(lvl[:, 0])
    halves = []
    for part in (order[: len(order) // 2], order[len(order) // 2:]):
        m = q[part].mean(0)
        nn = np.linalg.eigh((q[part] - m).T @ (q[part] - m))[1][:, 0]
        halves.append(nn if nn[1] < 0 else -nn)
    out['near_far_angle_deg'] = float(np.degrees(np.arccos(np.clip(halves[0] @ halves[1], -1, 1))))
    if out['near_far_angle_deg'] > 1.5:
        out['reason'] = 'NEAR_FAR_PLANES_DIFFER'
        return out
    out.update(ok=True, reason='OK')
    return out


def combine(frames, p: CalParams = CalParams(), nominal=None, gravity_up=None):
    """여러 프레임 → 판정. nominal = {'height','pitch','roll','verified'}(지금 설정. verified=True는 사람이 확인한 값). 실패하면 adopt=False 이고 nominal을 유지하라고 알린다.

    status
      REJECTED      : 자료 부족·불안정 → 기존 설정 유지
      SUSPECT       : 추정은 안정적이나 실측 범위·공칭값·중력과 어긋남 → 자동 채택하지 않음. 원인 후보를 표시
      CANDIDATE     : 모든 점검 통과. 그래도 사람 확인(줄자·정지 비교) 전에는 적용하지 않는다."""
    good = [f for f in frames if f.get('ok')]
    reasons = {}
    for f in frames:
        reasons[f['reason']] = reasons.get(f['reason'], 0) + 1
    out = {'status': 'REJECTED', 'adopt': False, 'frames': len(frames), 'accepted': len(good), 'frame_reasons': reasons,
           'keep': nominal, 'estimate': None, 'flags': []}
    if len(good) < p.min_frames or len(good) < p.min_accept_frac * len(frames):
        out['flags'].append('NOT_ENOUGH_ACCEPTED_FRAMES')
        return out
    arr = {k: np.array([f[k] for f in good]) for k in ('height', 'pitch', 'roll', 'rms', 'inlier_frac')}
    med = {k: float(np.median(v)) for k, v in arr.items()}
    mad = {k: float(1.4826 * np.median(np.abs(v - med[k]))) for k, v in arr.items()}
    use = np.ones(len(good), bool)                                  # 이상치 제거(중앙값에서 3·MAD 밖)
    for k, floor in (('height', 0.001), ('pitch', math.radians(0.1)), ('roll', math.radians(0.1))):
        use &= np.abs(arr[k] - med[k]) <= max(3 * mad[k], floor)
    est = {k: float(np.mean(arr[k][use])) for k in ('height', 'pitch', 'roll')}
    std = {k: float(np.std(arr[k][use])) for k in ('height', 'pitch', 'roll')}
    out['estimate'] = {'height_m': round(est['height'], 4), 'pitch_down_deg': round(math.degrees(est['pitch']), 3),
                       'roll_deg': round(math.degrees(est['roll']), 3), 'std_height_m': round(std['height'], 5),
                       'std_pitch_deg': round(math.degrees(std['pitch']), 4), 'std_roll_deg': round(math.degrees(std['roll']), 4),
                       'rms_m': round(med['rms'], 5), 'inlier_frac': round(med['inlier_frac'], 3), 'used_frames': int(use.sum())}
    if (std['height'] > p.max_height_std or math.degrees(max(std['pitch'], std['roll'])) > p.max_angle_std_deg
            or use.sum() < p.min_frames):
        out['flags'].append('UNSTABLE_ACROSS_FRAMES')
        return out
    out['status'] = 'CANDIDATE'
    h = est['height']
    out['estimate']['ratio_to_measured'] = round(h / p.measured_height, 4)
    if not p.measured_min - 0.0005 <= h <= p.measured_max + 0.0005:
        out['flags'].append('HEIGHT_OUTSIDE_MEASURED_RANGE(depth scale, TF origin, measurement or plane error: cannot tell from floor alone)')
    if abs(h - p.measured_height) > p.max_height_dev:
        out['flags'].append('HEIGHT_FAR_FROM_MEASURED')
        out['status'] = 'SUSPECT'
    if nominal:
        dp = math.degrees(est['pitch'] - nominal['pitch'])
        dr = math.degrees(est['roll'] - nominal.get('roll', 0.0))
        out['vs_nominal'] = {'d_height_m': round(h - nominal['height'], 4), 'd_pitch_deg': round(dp, 3), 'd_roll_deg': round(dr, 3)}
        if max(abs(dp), abs(dr)) > p.max_nominal_angle_dev_deg:
            out['flags'].append('ANGLE_FAR_FROM_NOMINAL')
            out['status'] = 'SUSPECT'
        # [r2] 검증된 보정이 있으면 IMU 유무와 무관하게 어긋난 바닥을 학습하지 않는다(r1: IMU 없이 횡경사를 CANDIDATE로 냄)
        if nominal.get('verified') and (math.hypot(dp, dr) > p.max_floor_gravity_deg
                                        or abs(h - nominal['height']) > p.max_verified_height_dev):
            out['flags'].append('DIFFERS_FROM_VERIFIED_CALIBRATION(terrain change or mount change: do not learn)')
            out['status'] = 'SUSPECT'
    if gravity_up is None:
        out['flags'].append('NO_IMU(cannot tell floor slope from mount angle: assumes robot stands on the same level plane it sees)')
        out['floor_vs_gravity_deg'] = None
        if nominal is None:
            out['status'] = 'SUSPECT'
    else:
        # 몸체가 바닥과 평행하게 서 있으면 '몸체의 위' = 바닥 법선. 중력과의 차 = 바닥(로봇이 선 면)의 수평 대비 기울기
        up = np.asarray(gravity_up, float) / np.linalg.norm(gravity_up)
        level = math.degrees(math.acos(max(-1.0, min(1.0, float(up[2])))))
        out['support_tilt_vs_gravity_deg'] = round(level, 3)
        # 보이는 바닥이 로봇이 선 면과 같은지: 공칭 장착값으로 옮긴 바닥 법선이 몸체 z와 이루는 각
        if nominal is not None:
            d = math.hypot(out['vs_nominal']['d_pitch_deg'], out['vs_nominal']['d_roll_deg'])
            out['floor_vs_nominal_body_deg'] = round(d, 3)
        if level > p.max_floor_gravity_deg:
            out['flags'].append('ROBOT_ON_SLOPE_OR_IMU_BIAS(do not learn mount calibration here)')
            out['status'] = 'SUSPECT'
        if nominal is not None and out['floor_vs_nominal_body_deg'] > p.max_floor_gravity_deg:
            out['flags'].append('VISIBLE_FLOOR_NOT_PARALLEL_TO_NOMINAL_BODY(slope ahead or mount changed: confirm on a known flat floor)')
            if nominal.get('verified'):                              # 검증된 보정이 있으면 어긋남은 학습하지 않는다
                out['status'] = 'SUSPECT'
    out['adopt'] = False                                             # 자동 적용 금지(사용자 지시). 후보만 낸다
    out['params'] = asdict(p)
    return out
