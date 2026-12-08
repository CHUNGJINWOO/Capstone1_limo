"""[Claude-06] 시계 경로 반례(Hypothesis 6.36). 대상: ../nan/clocksnap(d26 사본, 수정 없음). 알려진 결함은 strict xfail."""
import sys
from pathlib import Path
import pytest
from hypothesis import given, settings, strategies as st
SNAP = Path(__file__).resolve().parents[1] / 'nan' / 'clocksnap'
sys.path.insert(0, str(SNAP))
import clock_link, sync_monitor, chrony_parser                      # noqa: E402
assert Path(sync_monitor.__file__).parent == SNAP

CFG = settings(database=None, deadline=None, max_examples=300)
KEY, SID, S, MS = b'k' * 32, 'a' * 16, 1_000_000_000, 1_000_000
NOW = 1_800_000_000 * S
GOOD = dict(ref='%.3f' % (NOW / 1e9 - 1), sys='0.000000000', last='+0.000000000', rms='0.000050000', freq='0.000', resid='+0.000',
            skew='0.100', delay='0.001000000', disp='0.000300000', upd='8.0')
CSV = '7F7F0101,,10,{ref},{sys},{last},{rms},{freq},{resid},{skew},{delay},{disp},{upd},Normal'
extreme = st.one_of(st.floats(allow_nan=True, allow_infinity=True).map(repr), st.integers(-10 ** 30, 10 ** 30).map(str),
                    st.sampled_from(['1.7e308', '-1.7e308', '1e999', '-1', '', 'x']))
realistic = st.floats(min_value=0, max_value=0.01).map(lambda v: '%.9f' % v)


def judge(csv_fields, who):
    """파서가 받아들였다면 evaluate까지 예외 없이 가야 한다. 반환: 판정."""
    m = sync_monitor.SyncMonitor(sync_monitor.SyncConfig(robot_id='r', central_session_id='cs', require_auth=False))
    for role, upd in (('central', m.update_central), ('edge', m.update_edge_health)):
        f = dict(GOOD, **(csv_fields if role == who else {}))
        upd({'role': role, 'robot_id': 'r', 'sender_id': role, 'boot_id': role, 'session_id': role, 'seq': 1, 'wall_ns': NOW, 'mono_ns': S,
             'boottime_ns': S, 'chrony_csv': CSV.format(**f)}, S)
    req = m.issue_probe(S, NOW)
    m.on_probe_reply({'robot_id': 'r', 'central_session_id': 'cs', 'seq': req['seq'], 'probe_nonce': req['probe_nonce'], 'boot_id': 'edge',
                      't2_e_wall_ns': NOW + MS, 't2_e_mono_ns': S + MS, 't3_e_wall_ns': NOW + MS, 't3_e_mono_ns': S + MS}, S + 2 * MS, NOW + 2 * MS)
    return m.evaluate(S + S // 2)


# ---- 대조 ----
@CFG
@given(st.fixed_dictionaries({'delay': realistic, 'disp': realistic}), st.sampled_from(['central', 'edge']))
def test_control_negative_realistic_values_do_not_raise(f, who):
    judge(f, who)


def test_control_negative_good_is_ok():
    assert judge({}, 'edge').ok


@pytest.mark.xfail(strict=True, reason='양성 대조: 큰 지연은 ok가 아니어야 하므로 이 거짓 성질은 반례가 나와야 한다')
@CFG
@given(st.floats(min_value=1.0, max_value=1000.0))
def test_control_positive_false_property_is_found(delay):
    assert judge({'delay': '%.3f' % delay}, 'edge').ok


@CFG
@given(st.sampled_from(['ref', 'sys', 'last', 'rms', 'delay', 'disp', 'upd']), extreme, st.sampled_from(['central', 'edge']))
def test_other_fields_do_not_raise(field, value, who):
    judge({field: value}, who)


# ---- 결함 ----
@pytest.mark.xfail(strict=True, reason='skew·resid의 큰 유한값 → evaluate에서 OverflowError')
@CFG
@given(st.sampled_from(['skew', 'resid']), extreme, st.sampled_from(['central', 'edge']))
def test_ppm_fields_do_not_raise(field, value, who):
    judge({field: value}, who)


@pytest.mark.xfail(strict=True, reason='기준 시각이 먼 미래여도 정상 판정(노후 검사가 한 방향)')
@CFG
@given(st.floats(min_value=NOW / 1e9 + 600, max_value=1e18), st.sampled_from(['central', 'edge']))
def test_future_ref_time_is_not_ok(ref, who):
    assert not judge({'ref': '%.3f' % ref}, who).ok


nested = st.tuples(st.sampled_from(['[', '{"a":']), st.integers(1, 3900)).map(lambda p: (p[0] * p[1])[:4000])
anytext = st.one_of(st.text(max_size=200), nested)


class _Src:
    raw_bias_ns, synthetic = 0, True


@CFG
@given(st.text(max_size=300))
def test_control_negative_short_text_never_raises_central(s):
    t = clock_link.ClockMonitorThread('r', KEY, _Src())
    t.on_edge_health(s, S); t.on_probe_reply(s, S, NOW)


@pytest.mark.xfail(strict=True, reason='깊은 중첩 JSON → RecursionError(Central 감시기 입구)')
@CFG
@given(anytext)
def test_central_entry_never_raises(s):
    t = clock_link.ClockMonitorThread('r', KEY, _Src())
    t.on_edge_health(s, S); t.on_probe_reply(s, S, NOW)


@pytest.mark.xfail(strict=True, reason='깊은 중첩 JSON → RecursionError(Edge probe_reply, 호출부에 처리 없음)')
@CFG
@given(anytext)
def test_edge_probe_reply_never_raises(s):
    clock_link.probe_reply(s, 'r', 'edge', 0, KEY, S, NOW, S, session_id=SID)


loose = st.one_of(st.booleans(), st.none(), st.integers(-3, 3), st.floats(allow_nan=True), st.text(max_size=8), st.lists(st.integers(), max_size=2))


@pytest.mark.xfail(strict=True, reason="ClockGate: ok가 'false'·NaN·1이거나 latched_fault가 있어도 열림")
@CFG
@given(loose, st.one_of(st.none(), st.text(min_size=1, max_size=8)), st.booleans())
def test_gate_opens_only_on_true_without_fault(ok, fault, reprove):
    g = clock_link.ClockGate(1.0, 10.0 if reprove else None)
    g.feed({'central_session_id': 'cs', 'seq': 1, 'ok': ok, 'reason': 'x', 'latched_fault': fault}, S)
    g.check(S)
    assert not g.ok or (ok is True and fault is None)
