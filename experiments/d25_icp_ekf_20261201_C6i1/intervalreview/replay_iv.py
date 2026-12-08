#!/usr/bin/env python3
"""[Claude-06] 실로그 재생(읽기만). ① 감사 확률(p^20) vs 같은 자료의 실제 연속 통과 ② latest vs 감사식 interval(조정 추적 없음:
로그에 raw 시각이 없어 IMPL의 shift는 재생할 수 없다) ③ 단계 주입. 사용: python3 -s -B replay_iv.py"""
import json, re, sys
from pathlib import Path
import numpy as np

W = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/limo_runs/20261201_wifi_clock_investigation')
LIM = 20.0

print('== ① 감사 §2 확률: 순수 Wi-Fi 행렬 ping(0.2 s 간격, Tailscale 경로) 재계산 ==')
print('조건 | P(RTT≤40, 손실=실패) | p^20(독립) | 실제: 연속 20표본(4 s) 모두 통과 창 비율 | 실제: 10 s 안 2 Hz 뽑은 20개 모두 통과 | 직전 통과→통과 / 직전 실패→통과')
for run in ('matrix_wifi_204553', 'matrix_load_203159'):
    for d in sorted((W / run).glob('*.linkprobe')):
        f = d / 'icmp_ping.txt'
        if not f.exists():
            continue
        txt = f.read_text()
        got = {int(a): float(b) for a, b in re.findall(r'icmp_seq=(\d+) .*?time=([\d.]+) ms', txt)}
        m = re.search(r'(\d+) packets transmitted', txt)
        n = int(m.group(1)) if m else max(got)
        ok = np.array([got.get(i, 1e9) <= 40 for i in range(1, n + 1)])
        p = ok.mean()
        c20 = np.mean([ok[i:i + 20].all() for i in range(n - 19)])
        idx = np.round(np.arange(20) * 2.5).astype(int)
        c10 = np.mean([ok[i + idx].all() for i in range(n - idx[-1])])
        a = ok[1:][ok[:-1]].mean(); b = ok[1:][~ok[:-1]].mean()
        print('%s %-14s n=%d %.3f | %.4f | %.4f | %.4f | %.2f / %.2f' % (run[7:11], d.name[:-10], n, p, p ** 20, c20, c10, a, b))


def load(name):
    seen, P = set(), []
    for line in open(Path.home() / 'field_central' / name / 'net_status.jsonl'):
        if not line.startswith('{'):
            continue
        r = json.loads(line); hb = (r['adapter'].get('clock_sync') or {}).get('hb') or {}
        k = hb.get('probe_seq')
        if k is None or k in seen or hb.get('bound_lo_ns') is None or hb.get('chrony_worst_ns') is None:
            continue
        seen.add(k)
        P.append((r['t_mono'], hb['bound_lo_ns'] / 1e6, hb['bound_hi_ns'] / 1e6, hb['chrony_worst_ns'] / 1e6, k, 1.0 if hb.get('ok') else 0.0, 1.0 if hb.get('latched_fault') else 0.0))
    a = np.array(P).T
    return a


def judge(t, lo, hi, B, W_s=None, ppm=100.0):
    """probe마다: (통과, 모순) 배열. W_s=None이면 latest. 모순이면 감사 규칙은 영구 래치지만, 빈도를 세려고 그 시점부터 창을 새로 시작한다."""
    n = len(t); ok = np.zeros(n, bool); empty = np.zeros(n, bool); width = np.full(n, np.nan); start = 0; first = 0
    for i in range(n):
        if W_s is None:
            ok[i] = B[i] <= LIM and max(abs(lo[i]), abs(hi[i])) <= LIM
            continue
        j = max(start, int(np.searchsorted(t, t[i] - W_s, side='left')))
        age = t[i] - t[j:i + 1]
        dr = age * ppm * 1e-3                       # ppm × s = µs → ms
        a = (lo[j:i + 1] - dr).max(); b = (hi[j:i + 1] + dr).min()
        if a > b:
            empty[i] = True; start = i; first = i; a, b = lo[i], hi[i]
        width[i] = b - a
        established = (i - first) >= 3              # 첫 4개
        ok[i] = established and B[i] <= LIM and max(abs(a), abs(b)) <= LIM
    return ok, empty, width


def hold(t, ok):
    """(연속 20개 창 비율, T-A식 열린 시간 비율). 프로브 공백 > 2 s는 실패(만료). 첫 열림은 첫 정상, 이후 실패하면 20개·10 s 필요."""
    n = len(t); gap = np.diff(t, prepend=t[0]) > 2.0
    run = np.mean([ok[i - 19:i + 1].all() and not gap[i - 18:i + 1].any() for i in range(19, n)])
    had = False; interrupted = False; cnt = 0; since = None; opened = np.zeros(n, bool)
    for i in range(n):
        if gap[i] and had:
            interrupted, cnt, since = True, 0, None
        if ok[i]:
            if interrupted:
                if since is None:
                    since = t[i]
                cnt += 1
                if cnt >= 20 and t[i] - since >= 10.0:
                    interrupted = False
            had = True
        elif had:
            interrupted, cnt, since = True, 0, None
        opened[i] = had and ok[i] and not interrupted
    dt = np.minimum(np.diff(t, append=t[-1]), 2.0)
    return run, (dt * opened).sum() / dt.sum()


S = ['1201_191353', '1201_192300', '1201_195200', '1201_205615']
D = {s: load(s) for s in S}
print('\n== 자료 점검 ==')
for s in S:
    t, lo, hi, B, k, logged, latched = D[s]
    mine, _, _ = judge(t, lo, hi, B)
    print('%s probe %d개 / seq 범위 %d (기록 %.0f%%), %.0f s, 간격 p50 %.2f p99 %.2f 최대 %.1f s, 재계산 latest와 기록 ok 일치 %.1f%%, 기록된 래치 %d개, B>20 %.1f%%, RTT p50 %.1f ms' % (
        s, len(t), k.max() - k.min() + 1, 100 * len(t) / (k.max() - k.min() + 1), t[-1] - t[0], np.median(np.diff(t)), np.percentile(np.diff(t), 99), np.diff(t).max(),
        100 * np.mean(mine == logged.astype(bool)), latched.sum(), 100 * np.mean(B > 20), np.median(hi - lo)))
print('\n== ② 같은 자료의 latest 확률: p^20 vs 실제 ==')
for s in S:
    t, lo, hi, B = D[s][:4]
    ok, _, _ = judge(t, lo, hi, B)
    p = ok.mean(); run, op = hold(t, ok)
    r40 = (hi - lo) <= 40.5
    a = ok[1:][ok[:-1]].mean(); b = ok[1:][~ok[:-1]].mean()
    print('%s p=%.3f p^20=%.2g 실제 20연속 %.4f, T-A 열린 시간 %.1f%% | P(RTT≤40)=%.3f, RTT≤40인데 불통과 %.1f%% | 직전 통과→%.2f 직전 실패→%.2f' % (
        s, p, p ** 20, run, 100 * op, r40.mean(), 100 * np.mean(~ok[r40]), a, b))
print('\n== 감사식 interval(조정 추적 없음) 재생. 모순(빈 교집합)은 감사 규칙상 첫 번째에서 영구 래치 ==')
for ppm in (100.0, 200.0):
    for Ws in (2.0, 4.0, 15.0):
        for s in S:
            t, lo, hi, B = D[s][:4]
            ok, em, wd = judge(t, lo, hi, B, Ws, ppm)
            run, op = hold(t, ok)
            fi = int(np.argmax(em)) if em.any() else None
            ok_l = ok.copy()
            if fi is not None:
                ok_l[fi:] = False
            run_l, op_l = hold(t, ok_l)
            print('ppm %3.0f W %2.0fs %s: probe 통과 %.1f%%, 20연속 %.1f%%, T-A 열림 %.1f%% | 모순 %d회(첫 %s) → 래치 적용 시 열림 %.1f%% | 구간 폭 p50 %.1f ms' % (
                ppm, Ws, s, 100 * ok.mean(), 100 * run, 100 * op, em.sum(), '없음' if fi is None else '%.0f s' % (t[fi] - t[0]), 100 * op_l, np.nanmedian(wd)))
print('\n== 빠른 프로브 간격(감사: 15 s 안에 RTT<15 ms가 반드시 있다) ==')
for s in S:
    t, lo, hi, B = D[s][:4]
    for r in (15, 30):
        tt = t[(hi - lo) <= r]
        g = np.diff(np.concatenate(([t[0]], tt, [t[-1]])))
        win = np.mean([(((hi - lo) <= r) & (t > ti - 15) & (t <= ti)).any() for ti in t if ti - t[0] >= 15])
        print('%s RTT≤%d ms: %.1f%%, 최장 공백 %.1f s, 15 s 창에 1개 이상 %.1f%%' % (s, r, 100 * np.mean((hi - lo) <= r), g.max(), 100 * win))
print('\n== ③ 주입: t0부터 모든 구간을 +E ms 이동(raw에도 보이지 않는 단계. 실제 감시기는 보고 간 10 ms 초과 단계를 점프 검사로 먼저 래치) ==')
for Ws in (None, 2.0, 4.0, 15.0):
    for E in (25.0, -25.0, 40.0):
        tot = anyp = latched = 0; durs = []; npass = []
        for s in S:
            t, lo, hi, B = D[s][:4]
            for t0 in np.arange(t[0] + 20, t[-1] - 20, 3.0):
                a = int(np.searchsorted(t, t0)); i0 = max(0, int(np.searchsorted(t, t0 - 20))); i1 = int(np.searchsorted(t, t0 + 20))
                lo2, hi2 = lo[i0:i1].copy(), hi[i0:i1].copy(); k = a - i0
                lo2[k:] += E; hi2[k:] += E
                ok, em, _ = judge(t[i0:i1], lo2, hi2, B[i0:i1], Ws, 100.0)
                lat = np.nonzero(em[k:])[0]
                end = k + lat[0] if len(lat) else len(ok)
                fp = np.nonzero(ok[k:end])[0]
                tot += 1; latched += bool(len(lat)); anyp += bool(len(fp))
                durs.append(t[i0 + k + fp[-1]] - t[i0 + k] if len(fp) else 0.0); npass.append(len(fp))
        durs = np.array(durs)
        print('%-9s E=%+.0f ms: 주입 %d지점, 거짓 통과 있는 지점 %.1f%%, 통과 probe 평균 %.2f, 지속 p90 %.1f 최대 %.1f s, 20 s 안 모순 래치 %.1f%%' % (
            'latest' if Ws is None else 'W=%.0fs' % Ws, E, tot, 100 * anyp / tot, np.mean(npass), np.percentile(durs, 90), durs.max(), 100 * latched / tot))
