#!/usr/bin/env python3
"""[Claude-06] 표준 라이브러리 난수 속성 시험(설치 없음). P1 건전성(보이는 조정·예산 안 drift) P2 T-A 연결 P3 입력 내성.
사용: prop.py [시도 수]"""
import math, random, sys, collections
from harness import *
from sync_monitor import sign_clock_health

N = int(sys.argv[1]) if len(sys.argv) > 1 else 600


def trial(kind, seed):
    """성립해야 할 성질: 성공한 프로브 직후의 ok ⇒ |θ| ≤ 보고 상한(+50 µs). 반환 (직후 위반, 그 밖의 평가 위반, ok 수)"""
    rng = random.Random(seed)
    w = World(kind)
    w.c_adj = int(rng.uniform(-50, 50) * MS); w.theta = w.c_adj + int(rng.uniform(-30, 30) * MS); w.e_adj = int(rng.uniform(-50, 50) * MS)
    aware = rng.random() < 0.3
    strict = other = oks = 0
    for i in range(160):
        dt = S // 2 if rng.random() > 0.01 else int(rng.uniform(1, 20) * S)
        w.t += dt
        w.theta += int(rng.uniform(-80e-6, 80e-6) * dt)                      # 두 raw 시계의 상대 drift ≤ 80 ppm(보이지 않음)
        if rng.random() < 0.5:                                               # 보이는 slew
            d = int(rng.uniform(-0.4, 0.4) * MS); w.theta += d; w.e_adj += d
        if rng.random() < 0.02:                                              # 보이는 9 ms 이하 step
            d = int(rng.uniform(-9, 9) * MS); w.theta += d; w.e_adj += d
        if rng.random() < 0.01:                                              # Central 조정(보이는 step)
            d = int(rng.uniform(-9, 9) * MS); w.c_adj += d
        w.claim = w.offset if aware else 0
        w.health()
        sent = rng.random() > 0.05
        accepted = False
        if sent:
            delay = lambda: int(rng.choice((rng.uniform(0.05, 4), rng.uniform(0.05, 4), rng.uniform(4, 40), rng.uniform(40, 400))) * MS)
            accepted = w.probe(delay(), delay()) is None
        d = w.m.evaluate(w.t)
        if w.m.latched_fault:
            w.m.reset_generation(); continue                                 # 래치 뒤는 새 세대로(위반 탐색을 계속)
        if d.ok:
            oks += 1
            bad = d.worst_abs_error_ns is not None and abs(w.offset) > d.worst_abs_error_ns + 50_000
            if bad:
                if accepted:
                    strict += 1
                else:
                    other += 1
    return strict, other, oks


print('== P1 건전성: %d 시도 × 160 주기, 시드 0~%d ==' % (N, N - 1))
for kind in ('ALWAYS', 'NEVER', 'AUDIT', 'A', 'B', 'C', 'rfc8', 'MARZ'):
    tot = collections.Counter(); first = None
    for seed in range(N):
        s, o, k = trial(kind, seed)
        tot.update(strict=s, other=o, ok=k, trials_bad=bool(s))
        if s and first is None:
            first = seed
    print('%-6s ok %6d | 직후 위반 %5d (시도 %4d, 첫 시드 %s) | 프로브 없는 평가 위반 %5d' % (kind, tot['ok'], tot['strict'], tot['trials_bad'], first, tot['other']), flush=True)

print('\n== P2 T-A 연결: 게이트가 열린 뒤 단 한 번의 일시 현상 → 영구 래치되는가 (0.5 s 주기, 빠른 프로브) ==')


def ta(kind, name, glitch):
    w = World(kind)
    for _ in range(40):
        w.t += S // 2; w.health(); w.judge(); w.probe(2 * MS, 2 * MS); ok, why, g = w.judge()
    assert g, (kind, name, why)
    seen = glitch(w)
    for _ in range(60):
        w.t += S // 2; w.health(); w.judge(); w.probe(2 * MS, 2 * MS); ok, why, g = w.judge()
    print('%-5s %-34s 사유 %-34s 30 s 뒤 게이트 %s, 영구 래치 %s' % (kind, name, seen, '열림' if g else '닫힘', w.gate.latched_reason), flush=True)


def g_none(w):
    w.t += S // 2; w.health(); w.judge(); w.probe(2 * MS, 2 * MS); return w.judge()[1]


def g_slow(w):
    w.t += S // 2; w.health(); w.judge(); w.probe(300 * MS, 300 * MS); return w.judge()[1]


def g_issue_none(w):
    old = w.m.central_adj_fn; w.m.central_adj_fn = lambda: None
    w.t += S // 2; w.health(); w.judge()
    orig = w.m.on_probe_reply
    def h(*a):
        w.m.central_adj_fn = old; return orig(*a)
    w.m.on_probe_reply = h; w.probe(2 * MS, 2 * MS); w.m.on_probe_reply = orig
    return w.judge()[1]


def g_central_adj(w):
    orig = w.m.on_probe_reply
    def h(rep, t4, w4):
        w.c_adj += MS; return orig(rep, t4, w4 + MS)
    w.t += S // 2; w.health(); w.judge(); w.m.on_probe_reply = h; w.probe(2 * MS, 2 * MS); w.m.on_probe_reply = orig
    return w.judge()[1]


def g_eval_unreadable(w):
    w.t += S // 2; w.health(); w.judge(); w.probe(2 * MS, 2 * MS)
    old = w.m.central_adj_fn; w.m.central_adj_fn = lambda: None
    why = w.judge()[1]; w.m.central_adj_fn = old
    return why


for kind in ('A', 'C'):
    for name, fn in (('대조: 정상 프로브', g_none), ('왕복 600 ms 한 번', g_slow)) + (
            (('발행 때 adj 읽기 실패 한 번', g_issue_none), ('교환 중 Central 1 ms 조정 한 번', g_central_adj), ('평가 때 adj 읽기 실패 한 번', g_eval_unreadable)) if kind == 'C' else ()):
        ta(kind, name, fn)

print('\n== P3 입력 내성: 정상 메시지의 필드를 변형(서명 가능한 값은 다시 서명). 예외가 나면 실패 ==')
KEY = b'k' * 32
BAD = [None, '', 'x', -1, 0, 1.5, True, 10 ** 40, -(10 ** 40), float('nan'), float('inf'), [], {}, '1e999', '9' * 5000]


def fuzz(kind, n, auth):
    rng = random.Random(11); exc = collections.Counter(); calls = 0; example = {}
    for i in range(n):
        w = World(kind); w.m.cfg.require_auth = auth; w.m.auth_key = KEY
        t = w.t
        hm = {'role': 'edge', 'robot_id': 'r', 'sender_id': 'edge', 'boot_id': 'edge', 'session_id': 'edge', 'seq': 1, 'wall_ns': t, 'mono_ns': t,
              'boottime_ns': t, 'chrony_csv': CSV % (t / 1e9 - 1, 0.0)}
        w.m.update_central(sign_clock_health(dict(hm, role='central', sender_id='central', boot_id='central', session_id='central'), KEY), t)
        req = w.m.issue_probe(t, t)
        rep = {'robot_id': 'r', 'central_session_id': 'cs', 'seq': req['seq'], 'probe_nonce': req['probe_nonce'], 'boot_id': 'edge',
               't2_e_wall_ns': t + MS, 't2_e_mono_ns': t + MS, 't3_e_wall_ns': t + MS, 't3_e_mono_ns': t + MS, 't2_e_raw_ns': t + MS, 't3_e_raw_ns': t + MS}
        target = rng.choice(('health', 'reply', 'csv'))
        msg = hm if target != 'reply' else rep
        if target == 'csv':
            cols = hm['chrony_csv'].split(','); j = rng.randrange(len(cols)); cols[j] = str(rng.choice(('nan', 'inf', '-1', '1e999', '', 'x', '9' * 400, cols[j] + 'e9')))
            hm['chrony_csv'] = ','.join(cols)
        else:
            for _ in range(rng.choice((1, 1, 2))):
                k = rng.choice(list(msg))
                if rng.random() < 0.15:
                    msg.pop(k)
                else:
                    msg[k] = rng.choice(BAD)
        def signed(m):
            try:
                return sign_clock_health(m, KEY)
            except (TypeError, ValueError):
                return dict(m, hmac_hex='0' * 64)
        for step in (lambda: w.m.update_edge_health(signed(hm) if auth else hm, t),
                     lambda: w.m.on_probe_reply(signed(rep) if auth else rep, t + 2 * MS, t + 2 * MS),
                     lambda: w.judge()):
            calls += 1
            try:
                step()
            except Exception as e:
                key = (target, type(e).__name__)
                exc[key] += 1
                example.setdefault(key, (str(e)[:90], {k: (str(v)[:30]) for k, v in msg.items() if v in BAD or k == 'chrony_csv'} if target != 'csv' else hm['chrony_csv'][:120]))
                break
    print('%s auth=%s: 호출 %d, 예외 %d %s' % (kind, auth, calls, sum(exc.values()), dict(exc) if exc else ''))
    for k, v in example.items():
        print('    예 %s: %s %s' % (k, v[0], v[1]))


for kind in ('A', 'C'):
    for auth in (True, False):
        fuzz(kind, 4000, auth)
