#!/usr/bin/env python3
"""[Claude-06] 시계 3안 비교 도구: 실로그의 편도 지연 순서를 모형 시계에 흘리고 참 오프셋 θ를 알고 고장을 넣는다.
ROS 없음. snap/(d26 사본, SNAP_SHA256.txt)만 import.
A=latest, B=separated(S2: chrony 상한 + 프로브 반증), C=interval_drift. 대조: ALWAYS·NEVER·LIM40·AUDIT. 비교: rfc8, MARZ.
판정 단위: 'probe'(감시기 ok), 'gate'(ReprovingWatchdog, T-A 10 s). 거짓 통과 = 참 |θ| > 20.05 ms인데 ok/열림."""
import json, math, sys
from pathlib import Path
SNAP = Path(__file__).resolve().parent / 'snap'
sys.path.insert(0, str(SNAP))
import filters, sync_monitor, separated, clock_reprove
for m in (filters, sync_monitor, separated, clock_reprove):
    assert Path(m.__file__).parent == SNAP, m.__file__
from sync_monitor import SyncConfig, SyncMonitor, SyncDecision, SyncMode

MS, S = 1_000_000, 1_000_000_000
T0 = 1_800_000_000 * S
CSV = '7F7F0101,,10,%.6f,%.9f,+0.000000000,0.000050000,0.000,+0.000,0.100,0.001000000,0.000300000,8.0,Normal'


class Always(SyncMonitor):                              # 양성 대조: 무조건 ok
    def evaluate(self, now):
        return SyncDecision(True, 'OK', SyncMode.INTERNAL_RELATIVE, 0, 0, 0, 0, 0, None, None, None, 0)


class Never(SyncMonitor):                               # 음성 대조: 무조건 닫힘
    def evaluate(self, now):
        return SyncDecision(False, 'CLOCK_PROBE_EXPIRED', SyncMode.UNSYNCED, None, None, None, None, 0, None, None, None)


class Audit(filters.IntervalDriftMonitor):             # 양성 대조 2: 조정 추적 없는 감사 식
    def __init__(self, *a, **k):
        k['central_adj_fn'] = lambda: 0
        super().__init__(*a, **k)

    def _store(self, p, reply, now):
        self.samples.append(filters.Sample(p.seq, p.t4_c_mono_ns, p.offset_ns, p.asymmetry_bound_ns, 0, 0))


class Marzullo(filters.IntervalDriftMonitor):
    """비교용: 창 안 표본 구간의 '과반 겹침'(RFC 5905 선택 규칙을 시간 표본에 적용). 모순 래치 없음."""
    def _probe_bound(self, now, p, p_age):
        fresh = self._fresh(now)
        if not fresh or fresh[-1].seq != p.seq:
            return None, None, None, 0, 'CLOCK_NO_FRESH_SAMPLE'
        if len(fresh) < self.min_initial:
            return None, None, None, 0, 'CLOCK_EVIDENCE_INSUFFICIENT'
        adj_c = self.central_adj_fn(); last = fresh[-1]; edges = []
        for s in fresh:
            shift = (last.adj_e_ns - s.adj_e_ns) - (adj_c - s.adj_c_ns)
            half = s.half_ns + self._compute_drift_budget_ns(now - s.t4_mono_ns) + filters.ADJ_GUARD_NS
            edges += [(s.offset_ns + shift - half, -1), (s.offset_ns + shift + half, +1)]
        edges.sort(); n = len(fresh)
        for f in range((n + 1) // 2):                   # f < n/2
            need = n - f; c = 0; lo = hi = None
            for v, kind in edges:
                c -= kind
                if kind < 0 and c >= need and lo is None:
                    lo = v
                if kind > 0 and c + 1 >= need:
                    hi = v
            if lo is not None and hi is not None and lo <= hi:
                self.last_bounds = (lo, hi, n)
                off = (lo + hi) // 2
                return off, max(hi - off, off - lo), max(abs(lo), abs(hi)), 0, None
        return None, None, None, 0, 'CLOCK_NO_MAJORITY'


KINDS = {'A': SyncMonitor, 'B': separated.SeparatedMonitor, 'C': filters.IntervalDriftMonitor, 'rfc8': filters.RfcFilterMonitor, 'MARZ': Marzullo,
         'ALWAYS': Always, 'NEVER': Never, 'LIM40': SyncMonitor, 'AUDIT': Audit}


class World:
    def __init__(self, kind, gate_max_age_s=10.0):
        self.t, self.theta, self.claim, self.e_adj, self.c_adj, self.k = T0, 0, 0, 0, 0, 0
        cfg = SyncConfig(robot_id='r', central_session_id='cs', require_auth=False)
        if kind == 'LIM40':
            cfg.clock_limit_ns = 40 * MS
        kw = {'central_adj_fn': lambda: self.c_adj} if kind in ('C', 'MARZ', 'AUDIT') else {}
        self.m = KINDS[kind](cfg, None, **kw)
        self.gate = clock_reprove.ReprovingWatchdog(gate_max_age_s, 10.0)

    @property
    def offset(self):
        """참 상대 오프셋 Edge 벽시계 − Central 벽시계. theta·c_adj는 각 호스트 벽시계의 참 시각 대비 어긋남."""
        return self.theta - self.c_adj

    def health(self):
        self.k += 1
        for role, wall, sys_s, upd in (('central', self.t + self.c_adj, 0.0, self.m.update_central),
                                       ('edge', self.t + self.theta, self.claim / S, self.m.update_edge_health)):
            upd({'role': role, 'robot_id': 'r', 'sender_id': role, 'boot_id': role, 'session_id': role, 'seq': self.k, 'wall_ns': wall,
                 'mono_ns': self.t, 'boottime_ns': self.t, 'chrony_csv': CSV % (wall / 1e9 - 1, sys_s)}, self.t)

    def probe(self, up_ns, down_ns):
        req = self.m.issue_probe(self.t, self.t + self.c_adj)
        te = self.t + up_ns; t4 = te + down_ns; th = self.theta
        rep = {'robot_id': 'r', 'central_session_id': 'cs', 'seq': req['seq'], 'probe_nonce': req['probe_nonce'], 'boot_id': 'edge',
               't2_e_wall_ns': te + th, 't2_e_mono_ns': te, 't3_e_wall_ns': te + th, 't3_e_mono_ns': te,
               't2_e_raw_ns': te + th - self.e_adj, 't3_e_raw_ns': te + th - self.e_adj}
        self.t = t4
        return self.m.on_probe_reply(rep, t4, t4 + self.c_adj)

    def judge(self):
        st = self.m.emit_status_heartbeat(self.t)
        lo, hi, _ = getattr(self.m, 'last_bounds', (None, None, 0))
        p = self.m.last_probe
        st.update(bound_lo_ns=lo, bound_hi_ns=hi, probe_seq=getattr(p, 'seq', None),
                  probe_age_ns=None if p is None else self.t - p.t4_c_mono_ns)
        self.gate.on_monitor_status(st, self.t)
        g, why = self.gate.check(self.t)
        return st['ok'], st['reason'], g


def load_traces():
    out = {}
    for name in ('1201_191353', '1201_192300', '1201_195200', '1201_205615'):
        seen, rows = set(), []
        for line in open(Path.home() / 'field_central' / name / 'net_status.jsonl'):
            if not line.startswith('{'):
                continue
            r = json.loads(line); hb = (r['adapter'].get('clock_sync') or {}).get('hb') or {}
            k = hb.get('probe_seq')
            if k is None or k in seen or hb.get('bound_lo_ns') is None:
                continue
            seen.add(k)
            rows.append((r['t_mono'], max(int(hb['bound_hi_ns']), 50_000), max(int(-hb['bound_lo_ns']), 50_000), bool(hb.get('ok'))))
        out[name] = rows
    return out


# ---------- 고장: f(w, tau_s, sign, state) 를 매 프로브 전에 부른다 ----------
def _once(state, key):
    if key in state:
        return False
    state[key] = 1
    return True


def _step(w, ms, visible):
    d = int(ms * MS); w.theta += d
    if visible:
        w.e_adj += d


def f_none(w, tau, sg, st):
    pass


def f_const_unaware(w, tau, sg, st):
    if _once(st, 'c'):
        w.theta = sg * 25 * MS; w.e_adj = w.theta       # 시작부터 어긋나 있음


def f_const_aware(w, tau, sg, st):
    f_const_unaware(w, tau, sg, st); w.claim = w.theta


def _chrony_catches_up(w, tau, st, after=32.0):         # chrony가 다음 갱신(약 32 s)에야 앎
    w.claim = w.theta if tau >= after else 0


def f_step25_vis(w, tau, sg, st):
    if tau >= 0 and _once(st, 's'):
        _step(w, sg * 25, True)
    _chrony_catches_up(w, tau, st)


def f_step9x3_vis(w, tau, sg, st):
    for i in range(3):
        if tau >= 0.5 * i and _once(st, i):
            _step(w, sg * 9, True); break               # 프로브(약 0.5 s)당 한 번만: 점프 검사 아래
    _chrony_catches_up(w, tau, st)


def f_step9x3_invis(w, tau, sg, st):
    for i in range(3):
        if tau >= 0.5 * i and _once(st, i):
            _step(w, sg * 9, False); break
    _chrony_catches_up(w, tau, st)


def _slew(w, tau, sg, st, rate_ms_s, total_ms, visible):
    want = sg * min(max(tau, 0) * rate_ms_s, total_ms)
    cur = st.get('applied', 0.0)
    _step(w, want - cur, visible); st['applied'] = want


def f_slew_aware(w, tau, sg, st):
    _slew(w, tau, sg, st, 0.5, 30, True); w.claim = w.theta


def f_slew_unaware(w, tau, sg, st):
    _slew(w, tau, sg, st, 0.5, 30, True)


def f_rawrate(w, tau, sg, st):
    _slew(w, tau, sg, st, 0.4, 48, False)


FAULTS = {'F1_const25_unaware': f_const_unaware, 'F2_const25_aware': f_const_aware, 'F3_step25_visible': f_step25_vis,
          'F4_step9x3_visible': f_step9x3_vis, 'F5_slew500ppm_aware': f_slew_aware, 'F6_slew500ppm_unaware': f_slew_unaware,
          'F7_step9x3_rawinvisible': f_step9x3_invis, 'F8_rawrate400ppm': f_rawrate}


def run_segment(kind, rows, fault, t_inj, sign):
    """rows 구간을 흘린다. 반환: probe/gate의 (판정 수, ok 수, 참>20인 수, 거짓 통과 수, 거짓 통과 처음~끝 s), 래치, 사유 계수."""
    w = World(kind); st = {}
    r = {'n': 0, 'p_ok': 0, 'g_ok': 0, 'bad': 0, 'p_false': 0, 'g_false': 0, 'p_span': [None, None], 'g_span': [None, None], 'reasons': {}}
    base = rows[0][0]
    for tm, df, db, _ in rows:
        t_send = max(w.t, T0 + int((tm - base) * S))
        w.t = t_send
        tau = (tm - base) - t_inj
        fault(w, tau, sign, st)
        w.health()
        w.judge()                                        # 보내기 전 평가(프로브 만료 포착)
        w.probe(df, db)
        ok, why, g = w.judge()
        bad = abs(w.offset) > 20 * MS + 50_000
        r['n'] += 1; r['p_ok'] += ok; r['g_ok'] += g; r['bad'] += bad
        r['reasons'][why] = r['reasons'].get(why, 0) + 1
        for key, val in (('p', ok), ('g', g)):
            if val and bad:
                r[key + '_false'] += 1
                if r[key + '_span'][0] is None:
                    r[key + '_span'][0] = tm
                r[key + '_span'][1] = tm
    r['latched'] = w.m.latched_fault
    r['gate_latched'] = w.gate.latched_reason
    return r
