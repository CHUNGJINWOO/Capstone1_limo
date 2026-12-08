"""가상 시간 모의실험: **실제 감시기 클래스**(SyncMonitor 후보 A/B/C + 소비 측 IndependentSyncWatchdog)를 참 오차를 아는 시계 모형으로 구동한다.

왜: 실시간 시험(한 PC)에서는 참 오프셋을 임의로 만들 수 없고 드문 상황(비대칭 지연 중 점프 등)을 반복하기 어렵다. 여기서는 시각을 직접
넘기므로 같은 입력(같은 seed의 지연·유실)을 후보마다 그대로 줄 수 있고, 참 오프셋 θ(t)와 추정 상한을 시점마다 비교한다.

시계 모형(호스트 h, 참 시간 T[ns]):  raw_h = T·(1+r_h) + hidden_h(T)         하드웨어 시계(상대 drift r, 불연속 hidden은 가정 위반)
                                  mono_h = raw_h + slew_h(T)                 CLOCK_MONOTONIC(NTP slew 포함, step 제외)
                                  wall_h = raw_h + slew_h(T) + step_h(T)     CLOCK_REALTIME
  θ(T) = wall_E − wall_C.  suspend는 Edge의 raw·mono가 멈추고 boottime·wall이 흐르는 것으로 모사.
측정: ok = 소비 측이 정상(구동 가능 근거 있음). unsafe = ok인데 |θ|>20 ms(장애 직후 새 증거가 오기 전의 피할 수 없는 시간 포함).
      masked = **θ가 20 ms를 넘은 뒤에 만들어진 메시지가 Central에 도착하고도**(+0.15 s) ok인 시간 = 과거 측정이 장애를 가린 시간.
      escape = 감시기가 낸 상한 [lo,hi]가 θ를 놓친 평가 수(escape_ok는 ok일 때, escape_all은 감시기가 정상이라고 낸 모든 평가).
chrony 모형: Edge가 slew 중이면 남은 보정량을 'System time'으로 보고한다(chrony tracking의 의미). 'silent' 조건은 보고하지 않는다(가정 위반).
사용: clock_sim.py <출력.json> [seed 수]"""
import json
import math
import random
import sys
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate' / 'clock_sync'
sys.path.insert(0, str(CAND))
from filters import MONITORS                                    # noqa: E402
from sync_monitor import CLOCK_LIMIT_NS, IndependentSyncWatchdog, SyncConfig   # noqa: E402

MS = 1_000_000
S = 1_000_000_000
T0 = 1_800_000_000 * S
DUR = 60 * S
FAULT = 30 * S
TOL = 50_000                # 포함 판정 허용 오차 50 µs(정수 반올림·모형 해상도)


class Clock:
    def __init__(self, base_off=0, rate_ppm=0.0):
        self.base, self.rate = base_off, rate_ppm * 1e-6
        self.steps, self.slews, self.hidden, self.suspend = [], [], [], []     # (시각, 값) / (시작, 끝, ppm)

    def _susp(self, t):
        return sum(min(t - a, d) for a, d in self.suspend if t > a)

    def raw(self, t):
        return int((t - T0) * (1 + self.rate)) + T0 + sum(v for at, v in self.hidden if t >= at) - self._susp(t)

    def slew(self, t):
        return sum(int((min(t, b) - a) * p * 1e-6) for a, b, p in self.slews if t > a)

    def mono(self, t):
        return self.raw(t) + self.slew(t)

    def boottime(self, t):
        return self.mono(t) + self._susp(t)

    def wall(self, t):
        return self.mono(t) + self._susp(t) + self.base + sum(v for at, v in self.steps if t >= at)

    def adj(self, t):
        return self.wall(t) - self.raw(t)


def delay_profile(name):
    """(방향 'f'=C→E / 'b'=E→C, 시각, rng) → 지연 ns 또는 None(유실)."""
    def base(r):
        return int((0.8 + r.expovariate(1 / 0.4)) * MS)

    def f(direction, t, r):
        rel = t - T0
        if name == 'normal':
            return base(r)
        if name in ('d5', 'd15', 'd25', 'd45'):
            return int(float(name[1:]) * MS) + base(r) // 2
        if name == 'jitter12':
            return int(r.uniform(2, 22) * MS)
        if name == 'jitter30':
            return int(r.uniform(2, 58) * MS)
        if name == 'asym':                                      # E→C만 느림
            return int((35 if direction == 'b' else 1) * MS) + base(r) // 2
        if name == 'asym_rev':
            return int((35 if direction == 'f' else 1) * MS) + base(r) // 2
        if name == 'spike':
            return base(r) + (int(r.uniform(40, 150) * MS) if r.random() < 0.04 else 0)
        if name == 'congest':                                   # E→C 대기열: 대부분 느리고 가끔 빠짐
            if direction == 'b':
                q = 180 * (0.5 + 0.5 * math.sin(rel / S * 0.9)) + r.uniform(-20, 60)
                return int(max(1.0, q if r.random() > 0.12 else r.uniform(1, 15)) * MS)
            return base(r)
        if name == 'saturated':                                 # 양방향 지속 포화
            return int(r.uniform(150, 450) * MS) if direction == 'b' else int(r.uniform(5, 40) * MS)
        if name == 'switch':                                    # 20 s에 1.5 s 단절 뒤 지터 링크
            if 20 * S <= rel < 21.5 * S:
                return None
            return base(r) if rel < 20 * S else int(r.uniform(2, 22) * MS)
        if name == 'loss20':
            return None if r.random() < 0.2 else base(r)
        if name == 'reorder':
            return int((r.uniform(1, 3) if r.random() > 0.3 else r.uniform(300, 900)) * MS)
        raise ValueError(name)
    return f


def chrony_line(wall_ns, system_time_s=0.0):
    return '7F7F0101,,10,%.6f,%.9f,+0.000000000,0.000050000,0.000,+0.000,0.100,0.001000000,0.000300000,8.0,Normal' % (
        wall_ns / 1e9 - 1.0, system_time_s)


def run_one(kind, net, clock, seed, init_off_ms):
    rng = random.Random(seed)
    c, e = Clock(0, rng.uniform(-5, 5)), Clock(int(init_off_ms * MS), rng.uniform(-60, 60))
    violation = False                    # 후보 가정(raw drift·연속)을 깨는 조건
    boot = {'v': 'be-1'}
    probes_stop = None
    replay = False
    if clock.startswith('step_e'):
        e.steps.append((T0 + FAULT, int(float(clock[6:]) * MS)))
    elif clock.startswith('step_c'):
        c.steps.append((T0 + FAULT, int(float(clock[6:]) * MS)))
    elif clock == 'slew500':
        e.slews.append((T0 + 10 * S, T0 + 40 * S, 500))
    elif clock in ('slew5000', 'slew5000silent'):
        e.slews.append((T0 + FAULT, T0 + FAULT + 6 * S, 5000))
        violation = clock == 'slew5000silent'
    elif clock == 'hidden15':
        e.hidden.append((T0 + FAULT, 15 * MS)); violation = True
    elif clock == 'drift1000':
        e.rate = 1000e-6; violation = True
    elif clock == 'suspend1':
        e.suspend.append((T0 + FAULT, S))
    elif clock == 'reboot':
        pass
    elif clock.startswith('stop_then_step'):
        probes_stop = T0 + FAULT
        e.steps.append((T0 + FAULT + S, 30 * MS))
    elif clock == 'replay':
        replay = True
    prof = delay_profile(net)
    now = {'t': T0}
    cfg = SyncConfig(robot_id='limo-01', central_session_id='cs', require_auth=False)
    extra = {'central_adj_fn': lambda: c.adj(now['t'])} if kind.startswith('interval') else {}
    mon = MONITORS[kind](cfg, None, **extra)
    wd = IndependentSyncWatchdog(max_monitor_age_s=1.0)
    events, order = [], 0

    def push(t, what, data=None):
        nonlocal order
        order += 1
        events.append((t, order, what, data))
    for k in range(int(DUR / (0.5 * S))):
        t = T0 + int((0.5 * k + 0.05) * S)
        push(t, 'central_health', k + 1)
        d = prof('b', t, random.Random('%d/h/%d' % (seed, k)))
        if d is not None:
            msg_boot = 'be-2' if clock == 'reboot' and t >= T0 + FAULT else 'be-1'
            push(t + d, 'edge_health', {'gen': t, 'msg': {
                'role': 'edge', 'robot_id': 'limo-01', 'sender_id': 'edge', 'boot_id': msg_boot, 'session_id': 'es', 'seq': k + 1,
                'wall_ns': e.wall(t), 'mono_ns': e.mono(t), 'boottime_ns': e.boottime(t), 'chrony_csv': None}})
        push(t + 20 * MS, 'probe', k)
    for k in range(int(DUR / (0.1 * S))):
        push(T0 + int((0.1 * k + 0.1) * S), 'eval')
    import heapq
    heapq.heapify(events)
    def remaining(t):                                    # chrony가 알고 있는 남은 slew 보정량 [s]
        if clock == 'slew5000silent':
            return 0.0
        return sum((int((b - a) * p * 1e-6) - int((max(a, min(t, b)) - a) * p * 1e-6)) / 1e9 for a, b, p in e.slews if a <= t < b)
    step = int(0.01 * S)
    t_cross = next((T0 + step * k for k in range(int(DUR / step))
                    if abs(e.wall(T0 + step * k) - c.wall(T0 + step * k)) > CLOCK_LIMIT_NS), None)
    evidence = None                                      # θ가 한도를 넘은 뒤 만들어진 메시지의 첫 도착 시각
    block_after_cross = None
    masked = escape_all = 0
    first_ok = latched_at = None
    ok_time = unsafe = escape = mon_ok = evals = 0
    max_theta_ok = 0
    unsafe_runs, cur_unsafe = [], 0
    bound_widths = []
    ok_series = []
    for ev in events:                                    # chrony 남은 보정량은 실행 조건이 정해진 뒤 채운다
        if ev[2] == 'edge_health':
            ev[3]['msg']['chrony_csv'] = chrony_line(ev[3]['msg']['wall_ns'], remaining(ev[3]['gen']))
    while events:
        t, _, what, data = heapq.heappop(events)
        now['t'] = t
        if what == 'central_health':
            mon.update_central({'role': 'central', 'robot_id': 'limo-01', 'sender_id': 'c', 'boot_id': 'bc', 'session_id': 'cs1',
                                'seq': data, 'wall_ns': c.wall(t), 'mono_ns': c.mono(t), 'boottime_ns': c.boottime(t),
                                'chrony_csv': chrony_line(c.wall(t))}, c.mono(t))
            if evidence is None and t_cross is not None and t >= t_cross and c.steps:
                evidence = t                              # Central 자신의 조정은 자기 상태가 곧 증거
        elif what == 'edge_health':
            mon.update_edge_health(data['msg'], c.mono(t))
            if evidence is None and t_cross is not None and data['gen'] >= t_cross:
                evidence = t
        elif what == 'probe':
            if probes_stop is not None and t >= probes_stop:
                continue
            req = mon.issue_probe(c.mono(t), c.wall(t))
            df = prof('f', t, random.Random('%d/f/%d' % (seed, data)))
            if df is None:
                continue
            te = t + df
            te3 = te + 200_000
            db = prof('b', te3, random.Random('%d/b/%d' % (seed, data)))
            if db is None:
                continue
            msg_boot = 'be-2' if clock == 'reboot' and te >= T0 + FAULT else 'be-1'
            rep = {'robot_id': 'limo-01', 'central_session_id': 'cs', 'seq': req['seq'], 'probe_nonce': req['probe_nonce'], 'boot_id': msg_boot,
                   't2_e_wall_ns': e.wall(te), 't2_e_mono_ns': e.mono(te), 't2_e_raw_ns': e.raw(te),
                   't3_e_wall_ns': e.wall(te3), 't3_e_mono_ns': e.mono(te3), 't3_e_raw_ns': e.raw(te3)}
            push_t = te3 + db
            heapq.heappush(events, (push_t, 10**9 + data, 'reply', {'gen': te, 'msg': rep}))
            if replay:
                heapq.heappush(events, (push_t + 700 * MS, 2 * 10**9 + data, 'reply', {'gen': te, 'msg': dict(rep)}))
        elif what == 'reply':
            mon.on_probe_reply(data['msg'], c.mono(t), c.wall(t))
            if evidence is None and t_cross is not None and data['gen'] >= t_cross:
                evidence = t
        else:
            st = mon.emit_status_heartbeat(c.mono(t))
            wd.on_monitor_status(st, c.mono(t))
            ok, _ = wd.check(c.mono(t))
            theta = e.wall(t) - c.wall(t)
            evals += 1
            mon_ok += st['ok']
            lo, hi, _n = mon.last_bounds
            if st['ok'] and lo is not None and (theta < lo - TOL or theta > hi + TOL):
                escape_all += 1
            if t_cross is not None and t >= t_cross and not ok and block_after_cross is None:
                block_after_cross = (t - t_cross) / S
            if ok and abs(theta) > CLOCK_LIMIT_NS and evidence is not None and t > evidence + 150 * MS:
                masked += 1
            if ok:
                ok_time += 1
                first_ok = first_ok if first_ok is not None else (t - T0) / S
                max_theta_ok = max(max_theta_ok, abs(theta))
                if lo is not None:
                    bound_widths.append(hi - lo)
                    if theta < lo - TOL or theta > hi + TOL:
                        escape += 1
            if ok and abs(theta) > CLOCK_LIMIT_NS:
                unsafe += 1
                cur_unsafe += 1
            elif cur_unsafe:
                unsafe_runs.append(cur_unsafe)
                cur_unsafe = 0
            if wd.latched_reason and latched_at is None:
                latched_at = ((t - T0) / S, wd.latched_reason)
            ok_series.append((int(ok), int(abs(theta) > CLOCK_LIMIT_NS)))
    if cur_unsafe:
        unsafe_runs.append(cur_unsafe)
    return {'masked_s': masked * 0.1, 'escape_all': escape_all, 'block_after_cross_s': block_after_cross, 'first_ok_s': first_ok, 'avail': ok_time / evals, 'monitor_ok': mon_ok / evals, 'latched': latched_at,
            'unsafe_s': unsafe * 0.1, 'unsafe_longest_s': max(unsafe_runs, default=0) * 0.1, 'escape_evals': escape,
            'max_theta_ok_ms': max_theta_ok / MS, 'violation': violation,
            'bound_width_ms_p50': sorted(bound_widths)[len(bound_widths) // 2] / MS if bound_widths else None, 'series': ok_series}


# (이름, 네트워크, 시계 조건, 초기 오프셋 ms, 분류)
SCENARIOS = [(n, n, 'none', 3.0, 'healthy') for n in ('normal', 'd5', 'd15', 'd25', 'd45', 'jitter12', 'jitter30', 'asym', 'asym_rev', 'spike',
                                                        'congest', 'saturated', 'switch', 'loss20', 'reorder')]
SCENARIOS += [('near15_%s' % n, n, 'none', 15.0, 'healthy') for n in ('normal', 'jitter12', 'congest')]
SCENARIOS += [('replay_normal', 'normal', 'replay', 3.0, 'healthy')]
SCENARIOS += [('over25_%s' % n, n, 'none', 25.0, 'fault') for n in ('normal', 'jitter12', 'congest')]
SCENARIOS += [('%s_%s' % (cl, n), n, cl, off, 'fault') for cl, off in (('step_e30', 3.0), ('step_e12', 12.0), ('step_e9', 14.0), ('step_c30', 3.0),
                                                                       ('step_c-9', 14.0), ('slew500', 12.0), ('slew5000', 3.0), ('suspend1', 3.0),
                                                                       ('reboot', 3.0), ('stop_then_step', 3.0))
              for n in ('normal', 'jitter12', 'congest', 'spike')]
SCENARIOS += [('%s_%s' % (cl, n), n, cl, off, 'violation') for cl, off in (('hidden15', 12.0), ('drift1000', 3.0), ('slew5000silent', 12.0)) for n in ('normal', 'jitter12', 'congest')]


def main():
    out, seeds = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 20
    kinds = tuple(sys.argv[3].split(',')) if len(sys.argv) > 3 else ('latest', 'rfc8', 'interval', 'interval2')
    res = []
    for name, net, clock, off, cls in SCENARIOS:
        runs = {k: [run_one(k, net, clock, 1000 + s, off) for s in range(seeds)] for k in kinds}
        for k in kinds:
            r = runs[k]
            firsts = [x['first_ok_s'] for x in r if x['first_ok_s'] is not None]
            res.append({'scenario': name, 'class': cls, 'candidate': k, 'seeds': seeds,
                        'ever_ok': len(firsts), 'first_ok_s_p50': sorted(firsts)[len(firsts) // 2] if firsts else None,
                        'avail_mean': round(sum(x['avail'] for x in r) / seeds, 3), 'monitor_ok_mean': round(sum(x['monitor_ok'] for x in r) / seeds, 3),
                        'latched_runs': sum(1 for x in r if x['latched']),
                        'latch_reasons': sorted({x['latched'][1] for x in r if x['latched']}),
                        'unsafe_s_total': round(sum(x['unsafe_s'] for x in r), 1), 'unsafe_longest_s': round(max(x['unsafe_longest_s'] for x in r), 1),
                        'escape_ok': sum(x['escape_evals'] for x in r), 'escape_all': sum(x['escape_all'] for x in r),
                        'masked_s_total': round(sum(x['masked_s'] for x in r), 1), 'masked_longest_s': round(max(x['masked_s'] for x in r), 1),
                        'block_after_cross_s_max': max((x['block_after_cross_s'] for x in r if x['block_after_cross_s'] is not None), default=None),
                        'max_theta_ok_ms': round(max(x['max_theta_ok_ms'] for x in r), 2)})
        print(name, 'done', flush=True)
    json.dump({'limit_ms': CLOCK_LIMIT_NS / MS, 'duration_s': DUR / S, 'fault_at_s': FAULT / S, 'results': res}, open(out, 'w'), indent=1)


if __name__ == '__main__':
    main()
