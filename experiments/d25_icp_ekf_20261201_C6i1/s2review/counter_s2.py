#!/usr/bin/env python3
"""[Claude-06] S2(separated) 거짓 허용 반례. d26 원본은 읽기만(import). 모형 시계·ROS 없음. 사용: python3 -s -B counter_s2.py"""
import json, random, sys
from pathlib import Path
import numpy as np
D26 = Path(__file__).resolve().parents[2] / 'd26_wifi_clock_20261201_C3w1'
sys.path.insert(0, str(D26 / 'tests')); sys.path.insert(0, str(D26 / 'candidate/clock_sync'))
import test_filters as T
from test_filters import World, MS, S
from separated import SeparatedMonitor
from sync_monitor import SyncConfig


class Sep(World):
    def __init__(self, **cfg):
        super().__init__('latest', monitor_cls=SeparatedMonitor, config_cls=lambda **k: SyncConfig(**{**k, **cfg}))
        self.theta = 0


def span(w, n, up, down, health_theta=None):
    out = []
    for _ in range(n):
        d = w.cycle(up_ms=up() if callable(up) else up, down_ms=down() if callable(down) else down)
        out.append(d)
    return out


def say(name, text):
    print('[%s] %s' % (name, text), flush=True)


# A. chrony가 모르는 오차 + 느린 프로브만: 기간과 무관하게 계속 허용
for theta in (25, 60, 200):
    w = Sep(); w.theta = theta * MS; rng = random.Random(1)
    lo = theta + 1
    ds = span(w, 1200, lambda: rng.uniform(lo, lo + 80), lambda: rng.uniform(lo, lo + 80))
    s1 = World('latest'); s1.theta = theta * MS; rng2 = random.Random(1)
    d1 = span(s1, 1200, lambda: rng2.uniform(lo, lo + 80), lambda: rng2.uniform(lo, lo + 80))
    say('A', '시계 오차 %d ms, 편도 %d~%d ms 600 s: S2 통과 %d/1200, 래치 %s | 현행 통과 %d/1200' % (theta, lo, lo + 80, sum(d.ok for d in ds), w.m.latched_fault, sum(d.ok for d in d1)))
# A2. 부호와 방향: 양의 오차는 db(Edge→Central)가 작아야, 음의 오차는 df가 작아야 잡힌다
for theta, up, down in ((30, 2, 60), (30, 60, 2), (-30, 2, 60), (-30, 60, 2)):
    w = Sep(); w.theta = theta * MS
    ds = span(w, 100, up, down)
    say('A2', 'θ=%+d ms, Central→Edge %d / Edge→Central %d ms: S2 통과 %d/100, 래치 %s' % (theta, up, down, sum(d.ok for d in ds), w.m.latched_fault))
# B. 모순 래치는 새 세션에서 사라진다
w = Sep(); w.theta = 30 * MS
w.cycle(up_ms=1, down_ms=1); first = w.m.latched_fault
w.m.reset_generation('cs'); w.k += 0
ds = span(w, 40, 60, 60)
say('B', '빠른 프로브로 래치(%s) → reset_generation 뒤 느린 프로브: 통과 %d/40, 래치 %s' % (first, sum(d.ok for d in ds), w.m.latched_fault))
# C. 점프 검사(10 ms) 아래의 단계가 쌓임: chrony 상태값은 그대로
for step, n in ((9, 5), (4, 20)):
    w = Sep(); span(w, 4, 60, 60)
    res = []
    for _ in range(n):
        w.step_edge(step, visible=False); res.append(w.cycle(up_ms=300, down_ms=300))
    say('C', '%d ms 단계 %d회(보고 간격 0.5 s) → 실제 오차 %d ms: S2 마지막 판정 ok=%s, 래치 %s, B=%.2f ms' % (step, n, w.theta // MS, res[-1].ok, w.m.latched_fault, res[-1].chrony_worst_ns / 1e6))
w = Sep(); span(w, 4, 60, 60)
for _ in range(60):
    w.theta += int(8.0 * MS); d = w.cycle(up_ms=700, down_ms=700)
say('C', '8 ms/0.5 s(1.6 %% 속도 편차) 30 s → 실제 오차 %d ms: S2 ok=%s 래치 %s' % (w.theta // MS, d.ok, w.m.latched_fault))
# D. B 식: Central의 root delay가 Edge 값 이상이면 경로 지연 항이 0이 된다
base = T.CSV
for c_delay, e_delay in ((0.005, 0.045), (0.045, 0.045), (0.050, 0.045)):
    w = Sep()
    c_csv = base.replace('0.001000000,0.000300000', '%.9f,0.000300000' % c_delay)
    e_csv = base.replace('0.001000000,0.000300000', '%.9f,0.000300000' % e_delay)
    for _ in range(4):
        w.t += S // 2; w.k += 1
        for role, upd, csv in (('central', w.m.update_central, c_csv), ('edge', w.m.update_edge_health, e_csv)):
            upd({'role': role, 'robot_id': 'r', 'sender_id': role, 'boot_id': role, 'session_id': role, 'seq': w.k, 'wall_ns': w.t, 'mono_ns': w.t, 'boottime_ns': w.t, 'chrony_csv': csv % (w.t / 1e9 - 1)}, w.t)
        w.probe(up_ms=60, down_ms=60); d = w.m.evaluate(w.t)
    say('D', 'root delay Central %.0f ms, Edge %.0f ms → B = %.2f ms (ok=%s). Edge 자기 상한(|sys|+disp+delay/2)=%.1f ms' % (c_delay * 1e3, e_delay * 1e3, d.chrony_worst_ns / 1e6, d.ok, e_delay * 500 + 0.3))
# F. 기대 RefID가 설정되지 않으면 Edge가 다른 서버를 따라도 같은 식(B)이 쓰인다
w = Sep(); d = span(w, 4, 60, 60)[-1]
say('F', 'central_ip·expected_edge_ref_id 없음: expected_ref_id=%r, Edge RefID(7F7F0101)로 ok=%s → S2는 이 설정을 거부하지 않는다' % (w.m.expected_ref_id, d.ok))

# E·A3. 실측 지연 분포(오늘 4세션)에 지연을 더한 경우의 검출, S3의 '증명' 정의
paths = ['/home/USER_NAME/field_central/%s/net_status.jsonl' % n for n in ('1201_191353', '1201_192300', '1201_195200', '1201_205615')]
for p in paths:
    seen, P = set(), []
    for line in open(p):
        if not line.startswith('{'):
            continue
        r = json.loads(line); cs = r['adapter'].get('clock_sync') or {}; hb = cs.get('hb') or {}
        k = hb.get('probe_seq')
        if k is None or k in seen or hb.get('bound_lo_ns') is None or hb.get('chrony_worst_ns') is None:
            continue
        seen.add(k); P.append((r['t_mono'], hb['bound_lo_ns'] / 1e6, hb['bound_hi_ns'] / 1e6, hb['chrony_worst_ns'] / 1e6))
    t, lo, hi, B = np.array(P).T
    name = p.split('/')[-2]
    for extra in (0, 10, 20):
        line = []
        for E in (21, 30):
            # 참 오차 +E(또는 -E), 두 방향 편도에 extra를 더함
            gaps = []
            for sign in (1, -1):
                viol = (lo + sign * E - extra > B) | (hi + sign * E + extra < -B)
                idx = np.nonzero(viol)[0]
                edges = np.concatenate(([t[0]], t[idx], [t[-1]]))
                gaps.append((viol.mean(), np.diff(edges).max()))
            line.append('±%d ms: 모순 비율 +%.0f%%/−%.0f%%, 미검출 최장 %.0f/%.0f s' % (E, 100 * gaps[0][0], 100 * gaps[1][0], gaps[0][1], gaps[1][1]))
        say('A3', '%s 편도 +%d ms: %s (세션 %.0f s)' % (name, extra, ' | '.join(line), t[-1] - t[0]))
    off = (lo + hi) / 2; half = (hi - lo) / 2
    claimed = (half <= np.maximum(20 - B, 0)) & (lo <= B) & (hi >= -B)
    real = (np.abs(off) + half <= 20)
    say('E', "%s S3의 '증명' 표본 %d개 중 |off|+반왕복 > 20 ms(증명 아님) %d개 = %.1f%%" % (name, claimed.sum(), (claimed & ~real).sum(), 100 * (claimed & ~real).sum() / max(1, claimed.sum())))
    for Wn in (2, 5, 10):
        ok_b = (B <= 20) & (lo <= B) & (hi >= -B)
        s3c = ok_b & np.array([claimed[(t <= ti) & (t > ti - Wn)].any() for ti in t])
        s3r = ok_b & np.array([real[(t <= ti) & (t > ti - Wn)].any() for ti in t])
        run = lambda ok: np.mean([ok[max(0, i - 19):i + 1].all() and i >= 19 for i in range(len(ok))])
        say('E', '  W=%2ds 통과(10 s 연속): 문서 정의 %.1f%%(%.1f%%) → 실제 증명 요구 %.1f%%(%.1f%%)' % (Wn, 100 * s3c.mean(), 100 * run(s3c), 100 * s3r.mean(), 100 * run(s3r)))
say('Z', 'S3 정의 확인용 반례: B=3, off=15, 반왕복=17 → 겹침 있음, 반왕복≤17 → 문서의 증명 조건 참, 실제 오차는 32 ms까지 가능')
