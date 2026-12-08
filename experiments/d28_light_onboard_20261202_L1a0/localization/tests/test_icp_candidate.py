"""[Claude-06] ICP 후보(guard) 시험. 원본(6e8246a7)과 비교. Hypothesis 6.36, database=None. rclpy·메시지는 대체 모듈."""
import math
import numpy as np
import pytest
from hypothesis import given, settings, strategies as st
import icp_harness as H
import synth

CFG = settings(database=None, deadline=None, max_examples=60)
SC, TR = synth.generate('room_straight', 0)[:2]
SH = SC[:60]
TRUE_X = TR[59, 0] - TR[0, 0]
SPECIAL = [float('nan'), float('inf'), float('-inf'), 0.0, 1e308, -1e308]


def setf(f, v):
    return lambda m: setattr(m, f, v)


EDITS = ([setf(f, v) for f in ('angle_min', 'angle_increment') for v in SPECIAL] +
         [lambda m: setattr(m, 'ranges', np.full(len(m.ranges), r, np.float32)) for r in (0.16, 1.0, 9.4)] +
         [lambda m: setattr(m, 'ranges', np.full(len(m.ranges), np.nan, np.float32)), setf('angle_min', 1.0), setf('angle_increment', 0.05),
          lambda m: setattr(m, 'ranges', m.ranges[::-1].copy())])
edit = st.sampled_from(range(len(EDITS)))


def follows(which, edits=None, tol=0.2, scans=SH, true_x=TRUE_X, **kw):
    n, out, _ = H.run(which, scans, edits, **kw)
    assert out, 'odom 없음'
    assert all(math.isfinite(v) for o in out for v in o)
    assert abs(out[-1][1] - true_x) < tol and out[-1][0] >= scans[-1].t - 0.25, 'x=%.3f 참 %.3f 마지막 %.1f s 전 rej %s' % (out[-1][1], true_x, scans[-1].t - out[-1][0], getattr(n, 'rejects', None))
    return n, out


# ---- 대조: 원본은 결함을 가진다(시험이 결함을 볼 수 있음) ----
@pytest.mark.parametrize('idx,e', [(0, setf('angle_min', float('nan'))), (0, lambda m: setattr(m, 'ranges', np.full(len(m.ranges), 0.16, np.float32))), (5, setf('angle_increment', 0.0))])
def test_control_original_fails(idx, e):
    with pytest.raises(AssertionError):
        follows('orig', {idx: e})


def test_control_guard_off_equals_original():
    _, a, _ = H.run('orig', SH); _, b, _ = H.run('cand', SH, override={'guard_enabled': False})
    assert a == b


@pytest.mark.parametrize('name', sorted(synth.SCEN))
def test_clean_synthetic_identical_from_second_scan(name):
    if name == '_x':
        pytest.skip('임시')
    for seed in range(2):
        S = synth.generate(name, seed)[0]
        _, a, _ = H.run('orig', S); n, b, _ = H.run('cand', S)
        if n.rejects:
            # 정상 합성에서 원본과 달라지는 것은 원본 한 스텝이 물리 한계를 넘는 경우뿐이어야 한다(문 복도 1건: 참 0.014 m에 0.12 m).
            assert set(n.rejects) == {'MATCH_STEP_IMPLAUSIBLE'} and name == 'corr_doors', n.rejects
            continue
        assert [o[0] for o in b] == [o[0] for o in a[1:]], (n.rejects, len(a), len(b))
        assert np.allclose(np.array(a[1:]), np.array(b), atol=1e-12, rtol=0), n.rejects


@CFG
@given(edit)
def test_bad_first_scan_recovers(e):
    follows('cand', {0: EDITS[e]})


@CFG
@given(edit, st.integers(1, 40))
def test_bad_midrun_scan_recovers(e, idx):
    follows('cand', {idx: EDITS[e]})


@CFG
@given(st.dictionaries(st.integers(0, 45), edit, min_size=1, max_size=6))
def test_several_bad_scans_recover(d):
    follows('cand', {i: EDITS[e] for i, e in d.items()}, tol=0.25)


@CFG
@given(st.integers(2, 30), st.integers(2, 20))
def test_consecutive_bad_burst_recovers(start, length):
    follows('cand', {i: EDITS[1] for i in range(start, start + length)}, tol=0.14 * 0.1 * length + 0.2)


@pytest.mark.parametrize('e', [0, 6, 12, 15])
def test_all_scans_bad_publishes_nothing(e):
    n, out, inl = H.run('cand', SH, {i: EDITS[e] for i in range(len(SH))})
    assert out == [] and (not inl or max(inl) == 0.0), (len(out), inl[:5])


def test_scan_gap_resumes_without_jump():
    S = synth.generate('room_straight', 0)[0]
    _, out, _ = H.run('cand', S, skip=set(range(40, 70)))            # 3 s 끊김(약 0.42 m 이동)
    assert out[-1][0] >= S[-1].t - 0.25
    d = np.abs(np.diff([o[1] for o in out])) / np.diff([o[0] for o in out])
    assert d.max() < 0.7


@pytest.mark.parametrize('k,v', [('laser_x_offset', float('nan')), ('laser_x_offset', 1e9), ('max_correspondence_dist', float('nan')), ('max_icp_iterations', 0), ('max_speed', float('inf'))])
def test_bad_parameter_refuses_start(k, v):
    with pytest.raises(ValueError):
        H.run('cand', SH[:1], override={k: v})
