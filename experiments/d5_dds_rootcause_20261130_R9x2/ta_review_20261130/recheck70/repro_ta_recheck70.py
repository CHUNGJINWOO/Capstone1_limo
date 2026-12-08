#!/usr/bin/env python3
"""[재검토: patch 70 적용본] T-A 분류 규칙의 반례·대조 재현. 원 검토 시나리오의 기대를 수정 후 기준으로 바꾸고 새 우회·오탐 시나리오를 더함.
T-A(패치 62+70) 분류 규칙. ROS·네트워크·chrony 없음, 모의 시각(결정적).

실제 코드(복사본 copy_clock_sync/): SyncMonitor, ClockMonitorThread의 평가 반복(run)과 입력 함수, ClockGate, ReprovingWatchdog.
모의: 단조·벽시각, chrony tracking 한 줄, Edge 상태 보고·프로브의 전달/유실/지연.
각 시나리오를 T-A 켬(hold 10 s) 게이트와 끔(이전 동작) 게이트에 **같은 상태열**로 넣어 비교한다.
시험 키는 이 스크립트가 만든 값이며 실제 키가 아니다.
실행: python3 -B repro_ta_classification.py
"""
import json
import random
import re
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent / 'copy_clock_sync'))
import clock_link                                                   # noqa: E402

S = 1_000_000_000
MS = 1_000_000
STEP = 100 * MS
KEY = b'review-test-key-0123456789'
_NET = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d11_integ_v6_20261130_K2r7/candidate/edge_link/central_net.py').read_text()
HB_KEYS = re.findall(r"'([a-z_]+)'", re.search(r"'hb': None if s is None else \{k: s\.get\(k\) for k in \((.*?)\)\}", _NET, re.S).group(1))


class Clock:
    """clock_link가 보는 time 모듈 대체."""
    CLOCK_BOOTTIME = 7

    def __init__(self):
        self.t = 1000 * S
        self.wall0 = 1_800_000_000 * S

    def monotonic_ns(self):
        return self.t

    def monotonic(self):
        return self.t / S

    def time_ns(self):
        return self.wall0 + self.t

    def time(self):
        return self.time_ns() / S

    def clock_gettime_ns(self, _):
        return self.t

    def sleep(self, _):
        raise RuntimeError('sleep in simulated run')


def tracking(clk, bias=0, leap='Normal', ref='7F7F0101', ref_age=1.0, root_delay=0.001):
    ref_time = (clk.time_ns() + bias) / 1e9 - ref_age
    return '%s,,10,%.6f,0.000000000,+0.000000000,0.000050000,0.000,+0.000,0.100,%.9f,0.000300000,8.0,%s' % (
        ref, ref_time, root_delay, leap)


class Once:
    def __init__(self):
        self.done = False

    def is_set(self):
        d, self.done = self.done, True
        return d

    def wait(self, _):
        pass


class Sim:
    def __init__(self):
        self.clk = Clock()
        clock_link.time = self.clk
        src = SimpleNamespace(synthetic=True, raw_bias_ns=0)
        self.th = clock_link.ClockMonitorThread('limo-01', KEY, src)
        self.th.poller = SimpleNamespace(start=lambda: None, stop_event=None)
        self.gates = {'ta': clock_link.ClockGate(reprove_hold_s=10.0), 'base': clock_link.ClockGate(),
                      'local': clock_link.ClockGate(reprove_hold_s=10.0)}
        self.edge_seq = 0
        self.pending = []
        self.n = 0
        self.opened_at = {}
        self.closed_at = {}
        self.latched_at = {}
        # 바꿀 수 있는 조건
        self.health_on = True
        self.probe_on = True
        self.probe_drop = lambda k: False       # k = 프로브 번호
        self.rtt = 4 * MS
        self.edge_bias = 0
        self.edge_kw = {}
        self.central_kw = {}

    def step(self):
        c = self.clk
        c.t += STEP
        self.n += 1
        if self.n % 5 == 0:
            self.th._central_sample(tracking(c, **self.central_kw), 0)
            if self.health_on:
                self.edge_seq += 1
                msg = clock_link.health_message('edge', 'limo-01', 'edge-boot', '0123456789abcdef', self.edge_seq,
                                                tracking(c, bias=self.edge_bias, **self.edge_kw), self.edge_bias, KEY)
                self.th.on_edge_health(msg, c.t)
            k = self.n // 5
            if self.probe_on and not self.probe_drop(k):
                req = self.th.monitor.issue_probe(c.t, c.time_ns())
                self.pending.append((c.t + self.rtt, c.t, json.dumps(req), self.rtt, self.edge_bias))
        now = c.t
        due = [p for p in self.pending if p[0] <= now]
        self.pending = [p for p in self.pending if p[0] > now]
        for rx, t1, req, rtt, bias in due:
            c.t = t1 + rtt // 2
            reply = clock_link.probe_reply(req, 'limo-01', 'edge-boot', bias, KEY, c.t, c.time_ns(),
                                           session_id='0123456789abcdef')
            c.t = rx
            self.th.on_probe_reply(reply, rx, c.time_ns())
            c.t = now
        self.th.stop_event = Once()
        self.th.run()
        st = self.th.latest()
        for name, g in self.gates.items():
            g.feed({k: st.get(k) for k in HB_KEYS} if name == 'local' else st, st['issued_mono_ns'])
            g.check(c.t)
            if g.latched and name not in self.latched_at:
                self.latched_at[name] = (round(c.t / S - 1000, 1), g.latched)

    def run(self, seconds):
        for _ in range(int(round(seconds * S / STEP))):
            self.step()

    def up(self):
        self.run(5.0)
        assert all(g.ok for g in self.gates.values()), {k: g.reason for k, g in self.gates.items()}
        return self

    def summary(self):
        return {k: {'ok': g.ok, 'latched': g.latched, 'latched_at_s': self.latched_at.get(k, (None,))[0],
                    'cuts': g.cuts, 'reason': g.reason} for k, g in self.gates.items()}


RESULTS = []


def scenario(name, expect_ta_latched, body, note=''):
    s = Sim().up()
    body(s)
    r = s.summary()
    got = r['ta']['latched'] is not None
    local = r['local']['latched'] is not None
    RESULTS.append((name, got == expect_ta_latched and local == expect_ta_latched))
    print('\n## %s  %s' % (name, note))
    print('  T-A : %s' % r['ta'])
    print('  base: %s' % r['base'])
    print('  local(hb fields only): %s' % r['local'])
    print('  expect T-A latched=%s -> %s' % (expect_ta_latched, 'as expected' if got == expect_ta_latched and local == expect_ta_latched else 'DIFFERENT'))


def restore(s):
    s.health_on, s.probe_on, s.probe_drop, s.rtt, s.edge_bias = True, True, (lambda k: False), 4 * MS, 0
    s.edge_kw, s.central_kw = {}, {}
    s.run(16.0)


# ---------------- 대조: 이상은 프로브가 살아 있으면 래치된다 ----------------
def c_edge_unsync(s):
    s.edge_kw = {'leap': 'Not synchronised'}
    s.run(3.0)
    restore(s)


def c_central_unsync(s):
    s.central_kw = {'leap': 'Not synchronised'}
    s.run(3.0)
    restore(s)


scenario('C1 edge UNSYNCED while probes alive', True, c_edge_unsync, '(positive control)')
scenario('C2 central UNSYNCED while probes alive', True, c_central_unsync, '(positive control)')


# ---------------- 반례 후보 ⑤: 프로브가 끊긴 동안의 일시 이상 ----------------
def masked(side, kw):
    def body(s):
        s.probe_on = False
        s.run(3.0)                      # CLOCK_PROBE_EXPIRED 로 닫힘
        setattr(s, side + '_kw', kw)    # 닫힌 동안 상태 보고에 이상이 실림
        s.run(4.0)
        setattr(s, side + '_kw', {})    # 프로브가 돌아오기 전에 이상이 사라짐
        s.run(1.0)
        restore(s)
    return body


scenario('M1 edge UNSYNCED seen only while probes expired', True, masked('edge', {'leap': 'Not synchronised'}))
scenario('M2 central UNSYNCED only while probes expired', True, masked('central', {'leap': 'Not synchronised'}))
scenario('M3 central ref stale only while probes expired', True, masked('central', {'ref_age': 301.0}))
scenario('M4 edge chrony bound exceeded only while probes expired', True, masked('edge', {'root_delay': 0.06}))
scenario('M5 central source change while probes expired', True, masked('central', {'ref': 'C0A80001'}),
         '(control: update_central latches immediately)')


def persisting(s):
    s.probe_on = False
    s.run(3.0)
    s.edge_kw = {'leap': 'Not synchronised'}
    s.run(4.0)
    s.probe_on = True                   # 이상이 남은 채 프로브 복귀
    s.run(2.0)
    restore(s)


scenario('M6 edge UNSYNCED persists when probes return', True, persisting, '(control)')


def step_during_outage(s):
    s.probe_on = False
    s.health_on = False
    s.run(5.0)
    s.edge_bias = 30 * MS               # 링크가 끊긴 동안 LIMO 벽시각 step
    s.run(1.0)
    s.probe_on = True
    s.health_on = True
    s.run(3.0)
    restore(s)


scenario('M7 edge wall step during total outage', True, step_during_outage, '(control)')


# ---------------- ⑦ Edge 상태 보고만 끊김 ----------------
def gap(seconds):
    def body(s):
        s.health_on = False
        s.run(seconds)
        restore(s)
    return body


for g in (2.5, 3.0, 3.5):
    scenario('H1 health-only gap %.1f s' % g, False, gap(g), '(report gap with live probes)')
for g in (4.5, 6.0):
    scenario('H2 health-only gap %.1f s' % g, True, gap(g))


def gap_with_probe_loss(period, seconds):
    def body(s):
        s.health_on = False
        s.probe_drop = lambda k: k % period == 0      # period개마다 프로브 응답 하나 유실
        s.run(seconds)
        s.last_closed = s.gates['ta'].ok
        restore(s)
    return body


scenario('H3 60 s health stop, 1 of 3 probes lost (loss every 1.5 s)', True, gap_with_probe_loss(3, 60.0))
scenario('H4 60 s health stop, 1 of 4 probes lost (loss every 2.0 s)', True, gap_with_probe_loss(4, 60.0))
scenario('H5 60 s health stop, 1 of 8 probes lost (loss every 4.0 s)', True, gap_with_probe_loss(8, 60.0))


def closed_during_h3():
    s = Sim().up()
    s.health_on = False
    s.probe_drop = lambda k: k % 3 == 0
    opened = False
    for _ in range(600):
        s.step()
        if s.n > 100 and s.gates['ta'].ok:
            opened = True
    RESULTS.append(('H6 stays closed while health is missing', not opened))
    print('\n## H6 gate ever open during missing health (after first 5 s): %s' % opened)


closed_during_h3()


# ---------------- ① 한도·분류 ----------------
def drift(offsets, rtt_ms=4):
    def body(s):
        s.rtt = rtt_ms * MS
        for off in offsets:
            s.edge_bias = off * MS
            s.run(1.5)
        s.run(2.0)
        restore(s)
    return body


scenario('L1 offset ramps to +40 ms (8 ms steps, small RTT)', True, drift([8, 16, 24, 32, 40]))
# [r2] 24 ms에서 0으로 한 번에 되돌리면 되돌림 자체가 step(래치)이 되므로 8 ms씩 내린다(r1의 시험 오류).
scenario('L2 offset 24 ms, RTT 30 ms (interval straddles 20 ms)', False, drift([8, 16, 24, 16, 8, 0], rtt_ms=30),
         '(straddle = unproven, not latched)')


def gap_with_burst_loss(seconds):
    def body(s):
        s.health_on = False
        s.probe_drop = lambda k: k % 4 in (0, 1)              # 2초마다 프로브 응답 2개 연속 유실
        s.run(seconds)
        s.during = (s.gates['ta'].ok, s.gates['ta'].latched)
        print('  during outage (ok, latched) =', s.during)
        restore(s)
    return body


# [r2] r1의 H3·H4(1개씩 유실)는 모의 지터 0에서 프로브 나이가 1 s에 닿지 않아 예상과 달랐다. 2개 연속 유실로 다시 본다.
scenario('H7 60 s health stop, 2 consecutive probes lost every 2 s', True, gap_with_burst_loss(60.0),
         '(then health returns)')
scenario('H8 600 s health stop, 2 consecutive probes lost every 2 s', True, gap_with_burst_loss(600.0))


def slow_link(s):
    s.rtt = 60 * MS
    s.run(6.0)
    restore(s)


scenario('L3 RTT 60 ms, true offset 0', False, slow_link)


def reopen_timing():
    s = Sim().up()
    s.rtt = 60 * MS
    s.run(3.0)
    s.rtt = 4 * MS
    t0 = s.clk.t
    while not s.gates['ta'].ok and s.clk.t - t0 < 40 * S:
        s.step()
    dt = (s.clk.t - t0) / S
    RESULTS.append(('T1 reopen not earlier than 10 s', dt >= 10.0 and s.gates['ta'].ok))
    print('\n## T1 reopen after link restore: %.1f s (>= 10.0 expected), base latched=%s' % (dt, s.gates['base'].latched))


reopen_timing()

# ================= 재검토 추가: 우회 후보 =================
def excursion_in_health_gap(s):
    s.health_on = False
    s.run(2.3)                          # EDGE_HEALTH_EXPIRED (프로브는 생존)
    s.edge_bias = 40 * MS               # 프로브만 볼 수 있는 40 ms 어긋남
    s.run(0.8)
    s.edge_bias = 0                     # 상태 보고가 돌아오기 전에 원위치(보고끼리의 step 비교에는 안 보임)
    s.run(0.4)
    s.health_on = True
    restore(s)


def excursion_with_health(s):
    s.edge_bias = 40 * MS
    s.run(0.8)
    s.edge_bias = 0
    restore(s)


scenario('N1c 0.8 s +40 ms excursion with health alive', True, excursion_with_health, '(positive control)')
scenario('N1 probe-only +40 ms excursion inside a 3.5 s health gap', False, excursion_in_health_gap,
         '(residual path predicted from code: probe bound not examined while health expired)')


def burst_between_evals(s):
    s.edge_seq += 1
    c = s.clk
    for kw in ({'leap': 'Not synchronised'}, {}):
        msg = clock_link.health_message('edge', 'limo-01', 'edge-boot', '0123456789abcdef', s.edge_seq,
                                        tracking(c, **kw), 0, KEY)
        s.th.on_edge_health(msg, c.t)
        s.edge_seq += 1
    s.run(0.3)
    restore(s)


scenario('N2 anomalous+normal sample between two evaluations', True, burst_between_evals, '(stricter than base)')


def anomaly_before_first_ok():
    s = Sim()
    s.edge_kw = {'leap': 'Not synchronised'}
    s.run(4.0)
    s.edge_kw = {}
    s.run(6.0)
    r = s.summary()
    ok = r['ta']['ok'] and r['ta']['latched'] is None and r['local']['latched'] is None
    RESULTS.append(('N4 anomaly only before first ok does not latch', ok))
    print('\n## N4 anomaly only before first ok:', r['ta'], 'count=', s.th.latest().get('anomaly_count'), '->', 'as expected' if ok else 'DIFFERENT')


anomaly_before_first_ok()


# ================= 재검토 추가: 오탐 래치 =================
def outage_health_lag(lag, outage=8.0):
    def body(s):
        s.health_on = False
        s.probe_on = False
        s.run(outage)
        s.probe_on = True
        s.run(lag)
        s.health_on = True
        restore(s)
    return body


for lag in (0.5, 1.0, 1.5):
    scenario('F1 total outage 8 s, health returns %.1f s after probes' % lag, False, outage_health_lag(lag))
scenario('F2 total outage 8 s, health returns 2.6 s after probes', True, outage_health_lag(2.6), '(latched in 62 as well)')


def total_outage(seconds):
    def body(s):
        s.health_on = False
        s.probe_on = False
        s.run(seconds)
        restore(s)
    return body


for sec in (30.0, 120.0):
    scenario('F3 clean total outage %.0f s' % sec, False, total_outage(sec))


def flaps_without_ok(s):
    for _ in range(4):
        s.health_on = False
        s.probe_on = False
        s.run(4.0)
        s.probe_on = True
        s.run(0.9)                      # 프로브만 돌아오고 보고는 오기 전에 다시 끊김
    s.health_on = True
    restore(s)


scenario('F4 four flaps, probes back 0.9 s each, health never in between', True, flaps_without_ok,
         '(new in 70: accumulates across flaps; closing direction)')


def central_delay_change_over_outage(s):
    s.central_kw = {'root_delay': 0.060}
    s.edge_kw = {'root_delay': 0.060}
    s.run(2.0)
    s.health_on = False                 # LIMO 쪽만 끊김. 그 사이 노트북의 상위 지연값이 크게 줄어듦(네트워크 전환 모사)
    s.probe_on = False
    s.run(5.0)
    s.central_kw = {'root_delay': 0.001}
    s.run(3.0)
    s.edge_kw = {'root_delay': 0.001}
    s.health_on = True
    s.probe_on = True
    restore(s)


scenario('F5 central root_delay 60->1 ms while edge sample is stale', True, central_delay_change_over_outage,
         '(stale pair: old edge sample vs new central sample)')


def random_loss(p_probe, p_health, seconds, seed):
    rng = random.Random(seed)
    s = Sim().up()
    for _ in range(int(seconds * 10)):
        if s.n % 5 == 4:
            s.health_on = rng.random() >= p_health
            s.probe_on = rng.random() >= p_probe
        s.step()
    r = s.summary()['ta']
    return r


for p in (0.2, 0.4, 0.6):
    res = [random_loss(p, p, 600.0, seed) for seed in range(5)]
    print('\n## F6 random loss p=%.1f (probe, health independent), 600 s x5 seeds, no anomaly' % p)
    for r in res:
        print('  latched=%s at=%s cuts=%d' % (r['latched'], r['latched_at_s'], r['cuts']))
    if p <= 0.2:
        RESULTS.append(('F6 random loss 20%: no permanent latch', all(r['latched'] is None for r in res)))

print('\nSUMMARY %d/%d as expected' % (sum(ok for _, ok in RESULTS), len(RESULTS)))
for name, ok in RESULTS:
    print('  %s %s' % ('OK  ' if ok else 'DIFF', name))
