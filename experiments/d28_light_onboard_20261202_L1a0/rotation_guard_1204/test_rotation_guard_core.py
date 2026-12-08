"""회전 검사 계산부 단위시험. 양성 대조(가상 360° LiDAR)와 음성 시험을 함께 둔다."""
import math
from dataclasses import replace

import numpy as np
import pytest

import rotation_guard_core as core

REAL = core.Params()
FULL = replace(REAL, fov_half=math.pi + 0.1, min_valid_range=0.01)   # 가상의 전방위·근거리 LiDAR: 논리가 "통과"할 수도 있음을 보이는 대조


def scan(fill=3.0, p=REAL, half=None):
    """빈 방 스캔. 가상 전방위는 ±180° 보다 조금 넓게 만들어 끝 빔 부족이 없게 한다."""
    half = half if half is not None else (math.radians(110) if p.fov_half < 3 else math.pi + 0.3)
    inc = 0.0158267
    n = int(round(2 * half / inc)) + 1
    return (np.full(n, fill), -half, inc, 64.0)


def inputs(p=REAL, **kw):
    base = dict(scan=scan(p=p), scan_age=0.05, depth_pts=np.empty((0, 2)), depth_age=0.1,
                costmap_pts=np.empty((0, 2)), costmap_age=0.3, tf_age=0.05, laser_tf_ok=True)
    base.update(kw)
    return core.Inputs(**base)


def run(v, w, p=REAL, **kw):
    return core.decide(v, w, inputs(p=p, **kw), p)


@pytest.mark.parametrize('w', [0.45, -0.45, 0.15, -0.15])
def test_real_hardware_blocks_rotation_even_in_empty_room(w):
    v, wz, why, d = run(0.0, w)
    assert (v, wz) == (0.0, 0.0) and why == 'block:unobserved_blind_angle' and d['blind_angle'] > 0


@pytest.mark.parametrize('w', [0.45, -0.45, 0.1, -0.1])
def test_real_hardware_blocks_curve(w):
    assert run(0.08, w)[:2] == (0.0, 0.0)


@pytest.mark.parametrize('v,w', [(0.0, 0.45), (0.0, -0.45), (0.1, 0.3)])
def test_positive_control_virtual_360_lidar_passes_empty_room(v, w):
    out_v, out_w, why, d = run(v, w, p=FULL)
    assert why == 'pass:observed_free', (why, d)
    assert (out_v, out_w) == (v, w)


@pytest.mark.parametrize('w,point', [
    (0.45, (0.0, 0.165)), (-0.45, (0.0, 0.165)),     # 좌측(차체 옆 5.5 cm)
    (0.45, (0.0, -0.165)), (-0.45, (0.0, -0.165)),   # 우측
    (0.45, (-0.17, -0.10)), (-0.45, (-0.17, 0.10)),  # 후방 모서리
    (0.45, (0.17, 0.10)),                            # 전방 모서리
])
@pytest.mark.parametrize('source', ['costmap_pts', 'depth_pts'])
def test_side_and_rear_obstacle_vetoes_even_with_full_view(w, point, source):
    v, wz, why, d = run(0.0, w, p=FULL, **{source: np.array([point])})
    assert (v, wz) == (0.0, 0.0) and why.startswith('block:obstacle'), (why, d)


def test_scan_obstacle_in_sweep_blocks():
    r, amin, inc, rmax = scan(p=FULL)
    x, y = 0.0, 0.165                   # 차체 옆 5.5 cm
    b, d = math.atan2(y, x - 0.103), math.hypot(x - 0.103, y)
    r[int(round((b - amin) / inc))] = d
    assert run(0.0, 0.45, p=FULL, scan=(r, amin, inc, rmax))[2] == 'block:obstacle_scan'


def test_far_obstacle_does_not_veto():
    assert run(0.0, 0.45, p=FULL, costmap_pts=np.array([[1.0, 1.0]]))[2] == 'pass:observed_free'


@pytest.mark.parametrize('bad', [0.0, math.inf, math.nan, 0.03, 100.0])
def test_invalid_range_is_not_free(bad):
    r, amin, inc, rmax = scan(p=FULL)
    r[::3] = bad
    why = run(0.0, 0.45, p=FULL, scan=(r, amin, inc, rmax))[2]
    assert why.startswith('block:unobserved')


def test_occluded_is_not_free():
    why = run(0.0, 0.45, p=FULL, scan=scan(fill=0.06, p=FULL))[2]
    assert why.startswith('block:')


@pytest.mark.parametrize('key,age,reason', [
    ('scan_age', None, 'block:scan:NO_DATA'), ('scan_age', 0.31, 'block:scan:STALE'), ('scan_age', -0.2, 'block:scan:STALE'),
    ('depth_age', None, 'block:depth:NO_DATA'), ('depth_age', 0.6, 'block:depth:STALE'),
    ('costmap_age', None, 'block:costmap:NO_DATA'), ('costmap_age', 1.2, 'block:costmap:STALE'),
    ('tf_age', None, 'block:tf:NO_DATA'), ('tf_age', 0.5, 'block:tf:STALE'),
])
def test_stale_or_missing_input_blocks(key, age, reason):
    assert run(0.0, 0.45, p=FULL, **{key: age})[2] == reason


def test_laser_tf_mismatch_blocks():
    assert run(0.0, 0.45, p=FULL, laser_tf_ok=False)[2] == 'block:tf:LASER_MISMATCH'


@pytest.mark.parametrize('v,w,reason', [
    (-0.05, 0.0, 'block:reverse'), (-0.05, 0.4, 'block:reverse'), (math.nan, 0.0, 'block:nonfinite'),
    (0.0, math.inf, 'block:nonfinite'), (0.0, 1.0, 'block:over_limit'), (0.5, 0.2, 'block:over_limit'),
])
def test_reverse_and_bad_commands_blocked_even_with_full_view(v, w, reason):
    assert run(v, w, p=FULL)[:3] == (0.0, 0.0, reason)


def test_straight_passes_unchanged_and_zero_stays_zero():
    assert run(0.1, 0.01)[:3] == (0.1, 0.0, 'pass:straight_not_checked')
    assert run(0.0, 0.0)[:3] == (0.0, 0.0, 'zero')


def test_output_never_creates_motion():
    rng = np.random.default_rng(1)
    for _ in range(300):
        v, w = rng.uniform(-0.2, 0.2), rng.uniform(-0.6, 0.6)
        ov, ow, why, _ = run(v, w, p=FULL)
        assert ov >= 0 and (ov in (0.0, v)) and (ow in (0.0, w)), why


def test_swept_area_covers_corner_radius_and_grows_with_delay():
    a = core.required_points(0.0, 0.45, REAL)
    assert np.hypot(a[:, 0], a[:, 1]).max() > math.hypot(0.161, 0.11) + 0.04
    b = core.required_points(0.0, 0.45, replace(REAL, delay_s=1.0))
    assert len(b) >= len(a)
    assert core.trajectory(0.0, 0.45, replace(REAL, delay_s=1.0))[-1][2] > core.trajectory(0.0, 0.45, REAL)[-1][2]
