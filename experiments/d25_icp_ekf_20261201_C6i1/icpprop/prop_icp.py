#!/usr/bin/env python3
"""[Claude-06] ICP·신뢰도 속성 시험(표준 라이브러리 난수 + numpy 잡음, 설치 없음, ROS 없음). 합성 정지 스캔 쌍.
추정기: base(현 노드 식)·p2l(점-직선)·combo(p2l+Huber+자이로 초기값). 대조: ZERO(항상 0)·SIGNFLIP·ORACLE.
사용: prop_icp.py <시도 수>"""
import math, random, sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ekf'))
import ekf_dt as E                      # noqa: E402  (icp_lib·synth·forward_information 경로를 함께 잡는다)
L, S = E.L, E.synth
N = int(sys.argv[1])


def room(rng):
    a, b, c, d = (rng.uniform(1.5, 4.0) for _ in range(4))
    segs = S.poly((-a, -c), (b, -c), (b, d), (-a, d))
    for _ in range(rng.randint(2, 6)):
        for _try in range(20):
            x, y = rng.uniform(-a + .4, b - .4), rng.uniform(-c + .4, d - .4)
            if math.hypot(x, y) > 0.8:
                segs += S.box(x, y, rng.uniform(.2, .8), rng.uniform(.2, .8)); break
    return segs


def corridor(rng):
    w = rng.uniform(1.0, 2.4); off = rng.uniform(-w / 4, w / 4); far = rng.uniform(4, 30); back = rng.uniform(4, 30)
    top, bot = w / 2 + off, -w / 2 + off
    segs = [((-back, top), (far, top)), ((-back, bot), (far, bot))]
    if rng.random() < 0.7:
        segs.append(((far, bot), (far, top)))                           # 끝 벽(멀면 관측 약함)
    x = rng.uniform(0.5, 4)
    while rng.random() < 0.6 and x < far:                               # 문틀·홈
        side = rng.choice((top, bot)); dep = rng.uniform(.05, .25) * (1 if side == top else -1); wd = rng.uniform(.4, 1.0)
        segs += [((x, side), (x, side + dep)), ((x, side + dep), (x + wd, side + dep)), ((x + wd, side + dep), (x + wd, side))]
        x += rng.uniform(1.0, 4.0)
    return segs


def scan(segs, pose, nrng, noise=True, drop=0.05):
    x, y, a = pose
    ox = np.full(S.N, x + 0.103 * math.cos(a)); oy = np.full(S.N, y + 0.103 * math.sin(a))
    r = S.cast(segs, ox, oy, a + S.ANG, None)
    if noise:
        r = r + nrng.normal(0, 0.003 + 0.003 * np.minimum(r, 12))
        r[nrng.random(S.N) < drop] = np.inf
    r[~np.isfinite(r) | (r > 12)] = np.inf
    return SimpleNamespace(ranges=r.astype(np.float32), angle_min=S.A0, angle_increment=(S.A1 - S.A0) / (S.N - 1), range_min=0.01, range_max=64.0)


def compose(p, d):
    x, y, a = p
    return (x + d[0] * math.cos(a) - d[1] * math.sin(a), y + d[0] * math.sin(a) + d[1] * math.cos(a), a + d[2])


def estimate(kind, s0, s1, truth, gyro):
    if kind == 'ORACLE':
        return truth, None
    if kind == 'ZERO':
        return (0.0, 0.0, 0.0), None
    o = L.Odom(**L.VARIANTS['base' if kind == 'SIGNFLIP' else kind], with_quality=True)
    if o.step(0.0, s0) is None:
        return None, None
    r = o.step(0.1, s1, gyro)
    if r is None:
        return None, None
    d = (r['dx'], r['dy'], r['da'])
    if kind == 'SIGNFLIP':
        d = (d[0], d[1], -d[2])
    return d, r['q']


KINDS = ('ORACLE', 'ZERO', 'SIGNFLIP', 'base', 'p2l', 'combo')


def err(d, t):
    return math.hypot(d[0] - t[0], d[1] - t[1]), abs(math.atan2(math.sin(d[2] - t[2]), math.cos(d[2] - t[2])))


def prop_pairs(label, nrot, tol_t=0.01, tol_r=0.0087, noise=True, mirror=False):
    stat = {k: [] for k in KINDS}
    for seed in range(N):
        rng = random.Random(seed); nrng = np.random.default_rng(seed)
        segs = room(rng); p0 = (rng.uniform(-.2, .2), rng.uniform(-.2, .2), rng.uniform(-math.pi, math.pi))
        lo, hi = nrot
        rot = rng.choice((-1, 1)) * rng.uniform(lo, hi)
        d = (rng.uniform(-.05, .05), rng.uniform(-.01, .01), rot) if label != 'I1 같은 자세' else (0.0, 0.0, 0.0)
        p1 = compose(p0, d)
        s0, s1 = scan(segs, p0, nrng, noise), scan(segs, p1, nrng, noise)
        gz = d[2] + (rng.gauss(0, 0.002) if noise else 0.0)
        if mirror:
            ms = [((a[0], -a[1]), (b[0], -b[1])) for a, b in segs]
            q0 = (p0[0], -p0[1], -p0[2]); md = (d[0], -d[1], -d[2]); q1 = compose(q0, md)
            t0, t1 = scan(ms, q0, nrng, False), scan(ms, q1, nrng, False)
        for k in KINDS:
            e, _ = estimate(k, s0, s1, d, gz)
            if e is None:
                continue
            if mirror:
                m, _ = estimate(k, t0, t1, md, -gz)
                stat[k].append(err(m, (e[0], -e[1], -e[2])))
            else:
                stat[k].append(err(e, d))
    print('== %s (%d 시도, 허용 %.0f mm / %.2f°)' % (label, N, tol_t * 1e3, math.degrees(tol_r)))
    for k in KINDS:
        a = np.array(stat[k]); bad = (a[:, 0] > tol_t) | (a[:, 1] > tol_r)
        first = int(np.argmax(bad)) if bad.any() else None
        print('  %-8s 위반 %4d/%d (%.1f%%) | 병진 중앙 %.4f 최대 %.3f m | 회전 중앙 %.3f 최대 %.2f° | 첫 위반 시드 %s' % (
            k, bad.sum(), len(a), 100 * bad.mean(), np.median(a[:, 0]), a[:, 0].max(), math.degrees(np.median(a[:, 1])), math.degrees(a[:, 1].max()), first), flush=True)


def corrupt():
    print('== I4 손상 입력 (%d 시도): 예외·비유한 출력·유효점 20 미만에서의 출력' % N)
    for k in ('base', 'p2l', 'combo'):
        exc = {}; nonfinite = out_when_empty = empty = moved_const = 0
        for seed in range(N):
            rng = random.Random(10_000 + seed); nrng = np.random.default_rng(seed)
            segs = room(rng); s0, s1 = scan(segs, (0, 0, 0), nrng), scan(segs, (0.02, 0, 0.03), nrng)
            mode = rng.choice(('nan', 'neg', 'zero', 'inf', 'few', 'const', 'huge'))
            t = rng.choice((s0, s1)); r = t.ranges.copy()
            frac = rng.choice((0.1, 0.5, 0.95, 1.0))
            m = nrng.random(len(r)) < frac
            if mode == 'few':
                m = np.ones(len(r), bool); m[nrng.choice(len(r), rng.randint(0, 19), replace=False)] = False; r[m] = np.inf
            elif mode == 'const':
                r[:] = rng.choice((0.02, 1.0, 11.9))
            else:
                r[m] = {'nan': np.nan, 'neg': -1.0, 'zero': 0.0, 'inf': np.inf, 'huge': 1e30}[mode]
            t.ranges = r.astype(np.float32)
            valid = int((np.isfinite(r) & (r >= 0.01) & (r <= 64)).sum())
            try:
                e, _ = estimate(k, s0, s1, (0, 0, 0), 0.03)
            except Exception as ex:
                exc[(mode, type(ex).__name__)] = exc.get((mode, type(ex).__name__), 0) + 1; continue
            if e is None:
                empty += 1; continue
            nonfinite += not all(math.isfinite(v) for v in e)
            out_when_empty += valid < 20
        print('  %-6s 예외 %s | 비유한 출력 %d | 유효점<20인데 출력 %d | 출력 없음 %d' % (k, dict(exc) or 0, nonfinite, out_when_empty, empty), flush=True)


def reliability():
    print('== I5 방향 신뢰도: 복도 %d·방 %d 시도. 성질 "관측 가능 표시 ⇒ 전진 오차 ≤ 10 mm"' % (N, N))
    for k in ('base', 'p2l', 'combo'):
        rows = []
        for env, gen in (('복도', corridor), ('방', room)):
            for seed in range(N):
                rng = random.Random(20_000 + seed); nrng = np.random.default_rng(seed)
                segs = gen(rng); p0 = (0.0, 0.0, rng.uniform(-.2, .2))
                d = (rng.uniform(.014, .05), 0.0, rng.uniform(-.03, .03)); p1 = compose(p0, d)
                s0, s1 = scan(segs, p0, nrng), scan(segs, p1, nrng)
                e, q = estimate(k, s0, s1, d, d[2] + rng.gauss(0, 0.002))
                if e is None:
                    continue
                info = E.C.core.forward_information(s1.ranges, s1.angle_min, s1.angle_increment, s1.range_min, s1.range_max)
                rows.append((env, abs(e[0] - d[0]), None if q is None else q['fwd_se2'], info))
        for name, flag in (('노드 forward_information ≥ 0.01', lambda r: r[3] is None or r[3] >= E.C.core.LOW_FORWARD_INFO),
                           ('Hessian fwd_se2 ≥ 0.30', lambda r: r[2] is not None and r[2] >= 0.30),
                           ('둘 다', lambda r: (r[3] is None or r[3] >= E.C.core.LOW_FORWARD_INFO) and r[2] is not None and r[2] >= 0.30),
                           ('CTL 항상 관측 가능', lambda r: True), ('CTL 정답 표시', lambda r: r[1] <= 0.01)):
            line = '  %-6s %-30s' % (k, name)
            for env in ('복도', '방'):
                a = [r for r in rows if r[0] == env]; obs = [r for r in a if flag(r)]; bad = [r for r in a if r[1] > 0.01]
                line += ' | %s: 오차>10mm %.0f%%, 관측 가능 %.0f%%, 그중 위반 %.1f%%(%d), 나쁜 것 놓침 %.0f%%' % (
                    env, 100 * len(bad) / len(a), 100 * len(obs) / len(a), 100 * sum(r[1] > 0.01 for r in obs) / max(1, len(obs)),
                    sum(r[1] > 0.01 for r in obs), 100 * sum(flag(r) for r in bad) / max(1, len(bad)))
            print(line, flush=True)


prop_pairs('I1 같은 자세', (0, 0), 0.001, 0.002, noise=False)
prop_pairs('I2 회복(|회전| ≤ 0.15 rad)', (0.0, 0.15))
prop_pairs('I2L 큰 회전(0.2~0.35 rad/스캔)', (0.2, 0.35))
prop_pairs('I3 좌우 대칭(잡음 없음)', (0.0, 0.15), 0.002, 0.003, noise=False, mirror=True)
corrupt()
reliability()
