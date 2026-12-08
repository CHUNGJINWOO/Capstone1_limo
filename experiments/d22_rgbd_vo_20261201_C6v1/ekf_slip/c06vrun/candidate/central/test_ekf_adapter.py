"""[EKF 후보] 어댑터·출력 확인의 단위 시험(ROS 없음). 실행: python3 -m pytest -q 이 파일"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ekf_adapter_core as core                      # noqa: E402

S = 1_000_000_000


def feed(a, t, wheel=True, imu=True, icp=True):
    if wheel:
        a.wheel(int(t * S), int(t * S), t, 0.1, 0.0)
    if imu:
        a.imu(int(t * S), int(t * S), t, 0.0)
    if icp:
        a.icp(int(t * S), int(t * S), t, 0.1, 0.0, 0.0)


def test_mode_must_be_explicit():
    with pytest.raises(ValueError):
        core.Adapter('auto')


def test_full_requires_all_and_never_downgrades():
    a = core.Adapter('full')
    feed(a, 10.0, wheel=False, imu=False)
    ok, why = a.health(10.05)
    assert not ok and set(why) == {'WHEEL_MISSING_OR_STALE', 'IMU_MISSING_OR_STALE'}
    assert a.required == ('wheel', 'imu', 'icp')


@pytest.mark.parametrize('missing', ['wheel', 'imu', 'icp'])
def test_each_source_stale_then_recovers(missing):
    a = core.Adapter('full')
    feed(a, 10.0)
    assert a.health(10.05)[0]
    for k in range(1, 11):
        feed(a, 10.0 + 0.1 * k, **{missing: False})
    ok, why = a.health(11.0)
    assert not ok and why == [missing.upper() + '_MISSING_OR_STALE']
    feed(a, 11.1)
    assert a.health(11.15)[0]


def test_icp_mode_ignores_wheel_imu():
    a = core.Adapter('icp')
    assert a.wheel(S, S, 1.0, 0.1, 0.0) is None and a.imu(S, S, 1.0, 0.0) is None
    assert a.icp(S, S, 1.0, 0.1, 0.0, 0.0)
    assert a.health(1.1)[0]


@pytest.mark.parametrize('kw,reason', [
    (dict(vx=float('nan')), 'NOT_FINITE'), (dict(vx=0.9), 'OUT_OF_RANGE'), (dict(wz=3.0), 'OUT_OF_RANGE'),
    (dict(stamp=int(9.0 * S)), 'OLD'), (dict(stamp=int(10.5 * S)), 'FUTURE')])
def test_bad_icp_rejected(kw, reason):
    a = core.Adapter('full')
    args = dict(stamp=10 * S, vx=0.1, wz=0.0)
    args.update(kw)
    assert a.icp(args['stamp'], 10 * S, 10.0, args['vx'], 0.0, args['wz']) is None
    assert a.counts['icp:' + reason] == 1
    assert 'ICP_MISSING_OR_STALE' in a.health(10.0)[1]


def test_non_monotonic_rejected():
    a = core.Adapter('full')
    assert a.imu(10 * S, 10 * S, 10.0, 0.0)
    assert a.imu(10 * S, 10 * S, 10.01, 0.0) is None
    assert a.counts['imu:NON_MONOTONIC'] == 1


def test_covariances_are_not_driver_values():
    a = core.Adapter('full')
    assert a.wheel(S, S, 1.0, 0.1, 0.0)['var_vx'] == core.WHEEL_VAR['vx'] > 0
    assert a.imu(S, S, 1.0, 0.0)['var_wz'] == core.IMU_WZ_VAR > 1e-6


def room(forward_wall=True):
    """로봇 중심의 220° 스캔: 평행 벽(y=±1) 또는 여기에 앞쪽 벽(x=2)을 더한 것."""
    ang = np.linspace(-1.92, 1.92, 244)
    with np.errstate(divide='ignore'):
        r = np.abs(1.0 / np.sin(ang))
        if forward_wall:
            front = np.where(np.cos(ang) > 0, 2.0 / np.cos(ang), np.inf)
            r = np.minimum(r, front)
    r[r > 8] = np.inf
    return r, ang[0], ang[1] - ang[0]


def test_parallel_walls_degenerate_inflates_only_vx_in_full():
    r, a0, da = room(forward_wall=False)
    info = core.forward_information(r, a0, da, 0.01, 64.0)
    assert info is not None and info < core.LOW_FORWARD_INFO
    full, icp = core.Adapter('full'), core.Adapter('icp')
    for a in (full, icp):
        a.scan(S, info)
    v = full.icp(S, S, 1.0, 0.0, 0.0, 0.1)
    assert v['var_vx'] == core.DEGENERATE_VX_VAR and v['var_wz'] == core.ICP_VAR['wz'] and full.degenerate
    assert icp.icp(S, S, 1.0, 0.0, 0.0, 0.1)['var_vx'] == core.ICP_VAR['vx'] and icp.degenerate


def test_front_wall_not_degenerate():
    r, a0, da = room(forward_wall=True)
    assert core.forward_information(r, a0, da, 0.01, 64.0) > core.LOW_FORWARD_INFO


def test_information_matches_d23_function():
    src = Path(__file__).resolve()
    root = next(p for p in src.parents if p.name == 'experiments')
    other = root / 'd23_stall_motion_20261201_C3m1/candidate/safety/stall_motion.py'
    if not other.is_file():
        pytest.skip('d23 원본 없음')
    sys.dont_write_bytecode = True
    import importlib.util
    spec = importlib.util.spec_from_file_location('d23_sm', other)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    rng = np.random.default_rng(1)
    for wall in (True, False):
        r, a0, da = room(wall)
        r = r + rng.normal(0, 0.005, r.size)
        assert core.forward_information(r, a0, da, 0.01, 64.0) == m.forward_information(r, a0, da, 0.01, 64.0)


def test_output_guard():
    g = core.OutputGuard()
    assert g.check(S, 0, 0, 0, 1.0) == 'EKF_HEALTH_STALE'
    g.health(False, 1.0)
    assert g.check(S, 0, 0, 0, 1.1) == 'EKF_UNHEALTHY'
    g.health(True, 1.0)
    assert g.check(S, 0, 0, 0, 1.1) is None
    assert g.check(S, 0, 0, 0, 1.1) == 'EKF_NON_MONOTONIC'
    assert g.check(S + S // 30, math.nan, 0, 0, 1.1) == 'EKF_NOT_FINITE'
    assert g.check(S + S // 30, 0.5, 0, 0, 1.1) == 'EKF_JUMP'
    assert g.check(S + S // 20, 0.01, 0, 1.0, 1.1) == 'EKF_JUMP'
    assert g.check(S + S // 10, 0.02, 0, 0.01, 1.2) is None
    assert g.check(S + S // 5, 0.02, 0, 0.0, 2.0) == 'EKF_HEALTH_STALE'


def test_lifecycle_policy_closes_drive_for_ekf_processes():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'launch'))
    import lifecycle_policy as p
    assert p.classify(['/x/robot_localization/ekf_node', '--ros-args']) == 'prereq'
    assert p.classify(['python3', '-s', '-B', '/x/central/ekf_input_adapter.py']) == 'prereq'
