#!/usr/bin/env python3
"""[Claude-06] 시계 경로 비유한·이상 입력 반례(표준 라이브러리). clocksnap/(d26 사본)만 import, ROS·네트워크 없음.
A. 바이트 문자열 단계(Central ClockMonitorThread.on_*, Edge probe_reply, ClockGate.feed) B. chrony CSV 극단값 → 파서·evaluate."""
import json, math, random, sys, time, collections
from pathlib import Path
SNAP = Path(__file__).resolve().parent / 'clocksnap'
sys.path.insert(0, str(SNAP))
import clock_link, sync_monitor, filters, chrony_parser, clock_reprove
for m in (clock_link, sync_monitor, filters, chrony_parser, clock_reprove):
    assert Path(m.__file__).parent == SNAP
from sync_monitor import sign_clock_health, SyncConfig
KEY = b'k' * 32
SID = 'a' * 16
S, MS = 1_000_000_000, 1_000_000
CSV = '7F7F0101,,10,%s,%s,+0.000000000,0.000050000,0.000,%s,%s,%s,%s,8.0,Normal'
Src = type('Src', (), {'raw_bias_ns': 0, 'synthetic': True})


def thread(kind='latest', shadow=''):
    return clock_link.ClockMonitorThread('r', KEY, Src(), clock_filter=kind, shadow_filter=shadow)


TOK = ['NaN', 'Infinity', '-Infinity', '1e999', '-1', '0', '1.5', 'true', 'null', '""', '"x"', '[]', '{}', '9' * 30, '9' * 4301, '"' + 'a' * 200 + '"']
FIELDS = ['role', 'robot_id', 'sender_id', 'boot_id', 'session_id', 'seq', 'wall_ns', 'mono_ns', 'boottime_ns', 'chrony_csv', 'central_session_id', 'probe_nonce',
          't2_e_wall_ns', 't2_e_mono_ns', 't3_e_wall_ns', 't3_e_mono_ns', 't2_e_raw_ns', 't3_e_raw_ns', 'hmac_hex', 'declared']


def rand_text(rng):
    mode = rng.choice(('obj', 'obj', 'obj', 'deep', 'junk', 'scalar'))
    if mode == 'deep':
        n = rng.choice((10, 900, 1500, 3900)); return rng.choice(('[', '{"a":')) * n
    if mode == 'junk':
        return ''.join(rng.choice('{}[]",:0123456789eEtrunlNaIfiy.- ') for _ in range(rng.randrange(1, 80)))
    if mode == 'scalar':
        return rng.choice(TOK)
    body = ','.join('"%s":%s' % (rng.choice(FIELDS), rng.choice(TOK)) for _ in range(rng.randrange(1, 8)))
    base = '"robot_id":"r","central_session_id":"cs","seq":1,' if rng.random() < 0.5 else ''
    return '{' + base + body + '}'


def run_a(n=20000):
    exc = collections.defaultdict(collections.Counter); ex = {}
    rng = random.Random(5); t = 10 * S
    T = thread(); Tl = thread('latest', 'interval_drift')
    gate_p = clock_link.ClockGate(1.0); gate_r = clock_link.ClockGate(1.0, 10.0)
    for i in range(n):
        s = rand_text(rng)
        req = T.due_probe(); Tl.due_probe()
        calls = {'Central on_edge_health': lambda: T.on_edge_health(s, t), 'Central on_probe_reply': lambda: T.on_probe_reply(s, t, t),
                 'Central(그림자) on_probe_reply': lambda: Tl.on_probe_reply(s, t, t),
                 'Edge probe_reply': lambda: clock_link.probe_reply(s, 'r', 'edge', 0, KEY, t, t, t, session_id=SID)}
        try:
            d = json.loads(s)
        except Exception:
            d = None
        if isinstance(d, dict):
            calls['ClockGate.feed(prove 끔)'] = lambda: clock_link.ClockGate(1.0).feed(d, t)
            calls['ClockGate.feed(T-A)'] = lambda: clock_link.ClockGate(1.0, 10.0).feed(d, t)
        for name, f in calls.items():
            try:
                f()
            except BaseException as e:
                exc[name][type(e).__name__] += 1
                ex.setdefault((name, type(e).__name__), s[:70])
    T = thread(); req = T.due_probe(); now = time.monotonic_ns()
    rep = clock_link.probe_reply(req, 'r', 'edge', 0, KEY, now, time.time_ns(), time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW), session_id=SID)
    h = clock_link.health_message('edge', 'r', 'edge', SID, 1, CSV % ('1.0', '0.0', '+0.000', '0.100', '0.001', '0.0003'), 0, KEY)
    print('대조(서명된 정상 입력): Edge 응답 생성 %s | Central 상태 수락 %s | Central 응답 수락 %s' % (rep is not None, T.on_edge_health(h, now), T.on_probe_reply(rep, now + 10**7, time.time_ns())))
    print('== A. 임의 문자열 %d개 (인증 켠 경로는 HMAC 없는 입력)' % n)
    for name in ('Central on_edge_health', 'Central on_probe_reply', 'Central(그림자) on_probe_reply', 'Edge probe_reply', 'ClockGate.feed(prove 끔)', 'ClockGate.feed(T-A)'):
        print('  %-30s 예외 %s' % (name, dict(exc[name]) or 0))
    for k, v in ex.items():
        print('    예 %s %s: %r (길이 ≤ 4000 입력)' % (k[0], k[1], v))


def targeted():
    print('== A2. 겨냥한 상태 값 (ClockGate.feed: central_local이 NET_STATUS의 hb를 그대로 넣는다)')
    base = {'central_session_id': 'cs', 'seq': 5, 'ok': True, 'reason': 'OK', 'latched_fault': None, 'probe_seq': 1, 'probe_age_ns': 1, 'bound_lo_ns': -MS,
            'bound_hi_ns': MS, 'chrony_worst_ns': MS, 'anomaly_count': 0, 'anomaly': None}
    for change in ({}, {'seq': float('nan')}, {'ok': 'false'}, {'ok': float('nan')}, {'ok': 1}, {'latched_fault': 'X', 'ok': True}, {'anomaly_count': float('nan'), 'ok': True},
                   {'probe_seq': float('nan')}, {'bound_lo_ns': float('nan'), 'ok': False, 'reason': 'CLOCK_OFFSET_EXCEEDS_LIMIT'}):
        line = []
        for hold in (None, 10.0):
            g = clock_link.ClockGate(1.0, hold)
            try:
                g.feed(dict(base, **change), 10 * S); r = g.check(10 * S); line.append('%s %s' % (g.ok, g.reason))
            except Exception as e:
                line.append('예외 ' + type(e).__name__)
        print('  %-62s 기본: %-28s T-A: %s' % (change, line[0], line[1]))


def run_b():
    print('== B. chrony CSV 극단값 → 파서, 그 뒤 evaluate (Central·Edge 표본 + 정상 프로브)')
    now = 1_800_000_000 * S
    good = dict(ref='%.3f' % (now / 1e9 - 1), sys='0.000000000', resid='+0.000', skew='0.100', delay='0.001000000', disp='0.000300000')
    cases = [('대조', {}), ('ref_time 먼 미래 1e18', {'ref': '1e18'}), ('ref_time 1e308', {'ref': '1e308'}), ('resid 1.7e308', {'resid': '1.7e308'}),
             ('skew 1.7e308', {'skew': '1.7e308'}), ('skew+resid 1.7e308', {'skew': '1.7e308', 'resid': '1.7e308'}), ('skew 1e12', {'skew': '1e12'}),
             ('skew nan', {'skew': 'nan'}), ('resid inf', {'resid': 'inf'}), ('delay 1e999', {'delay': '1e999'}), ('delay 3e8', {'delay': '300000000'}),
             ('sys -NaN', {'sys': '-nan'}), ('disp -1', {'disp': '-1'})]
    for who in ('central', 'edge'):
        for name, ch in cases:
            m = sync_monitor.SyncMonitor(SyncConfig(robot_id='r', central_session_id='cs', require_auth=False))
            out = []
            try:
                for role, upd in (('central', m.update_central), ('edge', m.update_edge_health)):
                    v = dict(good, **(ch if role == who else {}))
                    w = upd({'role': role, 'robot_id': 'r', 'sender_id': role, 'boot_id': role, 'session_id': role, 'seq': 1, 'wall_ns': now, 'mono_ns': S, 'boottime_ns': S,
                             'chrony_csv': CSV % (v['ref'], v['sys'], v['resid'], v['skew'], v['delay'], v['disp'])}, S)
                    if role == who and w:
                        out.append(w)
                req = m.issue_probe(S, now)
                m.on_probe_reply({'robot_id': 'r', 'central_session_id': 'cs', 'seq': req['seq'], 'probe_nonce': req['probe_nonce'], 'boot_id': 'edge',
                                  't2_e_wall_ns': now + MS, 't2_e_mono_ns': S + MS, 't3_e_wall_ns': now + MS, 't3_e_mono_ns': S + MS}, S + 2 * MS, now + 2 * MS)
                for age in (0, S // 2):
                    d = m.evaluate(S + 2 * MS + age)
                    out.append('ok' if d.ok else d.reason)
            except Exception as e:
                out.append('예외 %s' % type(e).__name__)
            print('  %-7s %-22s %s' % (who, name, ' | '.join(out)))


run_a(); targeted(); run_b()
