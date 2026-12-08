"""[Claude-06] EKF 입력 관문 속성(Hypothesis). 성질: 통과한 값은 모두 유한·범위 안이고 시각이 최신·단조."""
import math
import sys
from pathlib import Path
import pytest
from hypothesis import given, settings, strategies as st
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ekf_gate'))
import ekf_input_gate_core as c

CFG = settings(database=None, deadline=None, max_examples=1500)
num = st.one_of(st.floats(allow_nan=True, allow_infinity=True), st.integers(-10 ** 20, 10 ** 20), st.sampled_from([None, '0.1', True]))
stamp = st.integers(-10 ** 10, 10 ** 10).map(lambda d: 10 ** 18 + d)
NOW = 10 ** 18


def good(v, lim):
    return type(v) is float and math.isfinite(v) and abs(v) <= lim


@CFG
@given(num, num, num, stamp, st.sampled_from(['odom', 'map', '']), st.sampled_from(['base_link', 'base_footprint', 'x']))
def test_wheel_output_is_safe(vx, vy, wz, s, f, ch):
    out = c.Gate().wheel(f, ch, s, NOW, 0.0, vx, vy, wz)
    if out is not None:
        assert good(out['vx'], 0.6) and good(out['vy'], 0.05) and -0.1e9 <= NOW - s <= 0.5e9 and f == 'odom'
        assert all(math.isfinite(out[k]) and out[k] > 0 for k in ('var_vx', 'var_vy'))


@CFG
@given(num, stamp, st.sampled_from(['imu_link', 'base_footprint', 'laser']))
def test_imu_output_is_safe(wz, s, f):
    out = c.Gate().imu(f, s, NOW, 0.0, wz)
    if out is not None:
        assert good(out['wz'], 4.0) and f != 'laser' and -0.1e9 <= NOW - s <= 0.5e9


def test_control_positive_accepts_normal_and_negative_rejects_nan():
    g = c.Gate()
    assert g.wheel('odom', 'base_footprint', NOW, NOW, 0.0, 0.14, 0.0, 0.0) and g.imu('imu_link', NOW, NOW, 0.0, 0.1)
    assert g.imu('imu_link', NOW + 1, NOW, 0.0, float('nan')) is None and g.imu('imu_link', NOW, NOW, 0.0, 0.1) is None      # 같은 시각 재수신
    assert g.health(0.1)[0] and not g.health(0.5)[0]
