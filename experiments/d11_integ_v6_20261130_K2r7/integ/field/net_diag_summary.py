"""[현장] net_diag.sh 기록 요약: ping 급등(>37 ms) 묶음의 빈도·간격과, 같은 시각의 무선 스캔·로밍 사건·재전송 증가를 맞춰 본다.
사용: python3 -I net_diag_summary.py <기록 폴더>
37 ms: 시계 프로브의 왕복이 이 정도를 넘으면 20 ms 상한(왕복/2 + 추정 차 + drift)을 벗어날 수 있다(실차 기록의 최소 초과 왕복 27~37 ms).
"""
import re
import sys

D = sys.argv[1]
LIMIT = 37.0


def read(name):
    try:
        return open('%s/%s' % (D, name), errors='replace').read()
    except OSError:
        return ''


events = {}
for side in ('laptop', 'limo'):
    ev = []
    for line in read('iw_event_%s.txt' % side).splitlines():
        m = re.match(r'\s*([\d.]+):?\s*(.*)', line)
        if m and float(m.group(1)) > 1e9:
            ev.append((float(m.group(1)), m.group(2)))
    events[side] = ev
    kinds = {}
    for _, text in ev:
        key = re.sub(r'.*?\(phy #\d+\):\s*', '', text).split(':')[0][:40]
        kinds[key] = kinds.get(key, 0) + 1
    print('무선 사건 %-6s %d건 %s' % (side, len(ev), kinds))
for name in ('laptop_to_limo', 'limo_to_laptop'):
    p = [(float(a), float(b)) for a, b in re.findall(r'\[([\d.]+)\].*time=([\d.]+) ms', read(name + '.txt'))]
    if not p:
        print(name, 'NO_DATA(성공으로 치지 않음)')
        continue
    v = sorted(x for _, x in p)
    q = lambda f: v[int(f * (len(v) - 1))]
    bad = [(t, x) for t, x in p if x > LIMIT]
    eps = []
    for t, x in bad:
        if eps and t - eps[-1][1] <= 2.0:
            eps[-1][1], eps[-1][2] = t, max(eps[-1][2], x)
        else:
            eps.append([t, t, x])
    dur = p[-1][0] - p[0][0]
    gaps = sorted(b[0] - a[1] for a, b in zip(eps, eps[1:]))
    print('%s 27~40ms %d개(%.2f%%), 40ms 초과 %d개, 20ms 초과 %d개' % (name, sum(27 <= x <= 40 for x in v), 100 * sum(27 <= x <= 40 for x in v) / len(v), sum(x > 40 for x in v), sum(x > 20 for x in v)))
    print('%s n=%d p50=%.1f p95=%.1f p99=%.1f max=%.1f ms | >%.0fms %d개, 묶음 %d회(%.2f/분), 간격 p50 %.0f s 최장 %.0f s'
          % (name, len(v), q(.5), q(.95), q(.99), v[-1], LIMIT, len(bad), len(eps), len(eps) / max(dur, 1) * 60,
             gaps[len(gaps) // 2] if gaps else dur, gaps[-1] if gaps else dur))
    for side in ('laptop', 'limo'):
        scans = [t for t, text in events[side] if 'scan' in text.lower() or 'roam' in text.lower() or 'connect' in text.lower()]
        near = sum(1 for a, b, _ in eps if any(a - 1.5 <= t <= b + 1.5 for t in scans))
        if scans:
            print('   급등 묶음 중 %s 스캔·연결 사건 ±1.5 s: %d/%d (사건 %d개)' % (side, near, len(eps), len(scans)))
    print('   급등 묶음(시작 s, 최대 ms):', [(round(a - p[0][0]), round(m)) for a, _, m in eps][:40])
for side in ('laptop', 'limo'):
    rows = read('station_%s.txt' % side).splitlines()
    if not rows:
        print('station', side, 'NO_DATA')
        continue
    pick = lambda key: [float(m.group(1)) for r in rows for m in [re.search(key + r'=(-?[\d.]+)', r)] if m]
    aps = sorted({m.group(1) for r in rows for m in [re.search(r'ap=(\S+)', r)] if m})
    ps = sorted({m.group(1) for r in rows for m in [re.search(r'Power Management:(\w+)', r)] if m})
    ret, fail, sig = pick('txretries'), pick('txfailed'), pick('signalavg')
    load = pick('load')
    print('station %-6s 표본 %d AP=%s 절전=%s 재전송 +%s 실패 +%s 신호 %s..%s dBm 부하 최대 %.2f'
          % (side, len(rows), aps, ps, int(ret[-1] - ret[0]) if ret else '?', int(fail[-1] - fail[0]) if fail else '?',
             min(sig) if sig else '?', max(sig) if sig else '?', max(load) if load else -1))
