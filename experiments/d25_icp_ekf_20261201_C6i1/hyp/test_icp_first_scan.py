"""[Claude-06] ICP 첫 스캔 고정 반례(Hypothesis 6.36). 대상: 배포 노드 원본 6e8246a7(수정 없음). 알려진 결함은 strict xfail(고쳐지면 XPASS로 알림)."""
import math
from types import SimpleNamespace
import numpy as np
import pytest
from hypothesis import given, settings, strategies as st
import icp_stub as H

CFG = settings(database=None, deadline=None, max_examples=60)
SCANS, TRUTH = H.scans()
N_RUN = 45                                            # 4.5 s: 1 s 정지 뒤 0.14 m/s, 참 이동 약 0.47 m
TRUE_X = TRUTH[N_RUN - 1, 0] - TRUTH[0, 0]
SPECIAL = st.sampled_from([float('nan'), float('inf'), float('-inf'), 0.0, 1e308, -1e308])


def run(edit_index, edit, icp=None):
    H.OVERRIDE.clear()
    node = H.N.LidarScanMatcherOdomNode()
    if icp:
        node.icp_2d = icp(node)
    for i, s in enumerate(SCANS[:N_RUN]):
        m = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=int(s.t), nanosec=int((s.t % 1) * 1e9))), ranges=s.ranges.copy(),
                            angle_min=s.angle_min, angle_increment=s.angle_increment, range_min=s.range_min, range_max=s.range_max)
        if i == edit_index:
            edit(m)
        with np.errstate(all='ignore'):
            node.on_scan(m)
    last = node.pub_odom.msgs[-1]
    return last.pose.pose.position.x, last.pose.pose.position.y, node.last_inliers


def follows(x, y, inl):
    """성질: 정상 스캔이 이어지면 이동을 다시 따라간다."""
    assert math.isfinite(x) and math.isfinite(y)
    assert abs(x - TRUE_X) < 0.2, 'x=%.3f 참 %.3f inlier %.0f' % (x, TRUE_X, inl)


angle_edit = st.tuples(st.sampled_from(['angle_min', 'angle_increment']), SPECIAL)


# ---- 대조 ----
def test_control_negative_clean_run_follows():
    follows(*run(-1, None))


@pytest.mark.xfail(strict=True, reason='양성 대조: 정합을 끈 노드는 성질을 어겨야 한다')
def test_control_positive_frozen_icp_is_detected():
    follows(*run(-1, None, icp=lambda node: (lambda src, dst, init: init)))


nonfinite_edit = st.tuples(st.sampled_from(['angle_min', 'angle_increment']), st.sampled_from([float('nan'), float('inf'), float('-inf')]))


@CFG
@given(nonfinite_edit, st.integers(min_value=5, max_value=30))
def test_control_midrun_nonfinite_scan_recovers(edit, idx):
    follows(*run(idx, lambda m: setattr(m, *edit)))


# ---- 결함 ----
@pytest.mark.xfail(strict=True, reason='첫 스캔의 angle 메타데이터 하나가 이상하면 영구 고정')
@CFG
@given(angle_edit)
def test_first_scan_bad_angle_recovers(edit):
    follows(*run(0, lambda m: setattr(m, *edit)))


@pytest.mark.xfail(strict=True, reason='NaN 아닌 첫 스캔(전부 같은 거리: 가림·원거리)에도 영구 고정')
@CFG
@given(st.floats(min_value=0.15, max_value=9.5))
def test_first_scan_uniform_range_recovers(r):
    follows(*run(0, lambda m: setattr(m, 'ranges', np.full(len(m.ranges), r, np.float32))))


@CFG
@given(st.integers(0, 44), angle_edit)
def test_output_always_finite(idx, edit):
    x, y, _ = run(idx, lambda m: setattr(m, *edit))
    assert math.isfinite(x) and math.isfinite(y)


@pytest.mark.xfail(strict=True, reason='[r1에서 Hypothesis가 발견] 중간의 유한한 이상 스캔 1개(각도 증분 0)가 keyframe으로 채택돼 영구 고장')
@CFG
@given(st.integers(min_value=5, max_value=30))
def test_midrun_zero_increment_scan_recovers(idx):
    follows(*run(idx, lambda m: setattr(m, 'angle_increment', 0.0)))
