#!/usr/bin/env python3
"""RAPL 에너지 카운터를 읽기만 해서 평균 전력을 계산한다(sudo 필요: energy_uj는 root 전용). 쓰기 없음.
 - 카운터 순환: max_energy_range_uj 를 이용해 (now - prev) 가 음수면 + max_range 로 보정(순환 횟수 기록).
 - 시간: sleep 값을 믿지 않고 time.monotonic_ns() 로 실제 구간 시간을 측정해 W = ΔJ / Δt (소수 3자리).
 - 1초 간격 10샘플의 구간별 W와 최소/최대/전체 평균을 출력한다(1 Hz 평균이므로 ms 피크는 보이지 않는다)."""
import sys, time
def rd(p):
    with open(p) as f: return int(f.read().strip())
doms = [('package-0', '/sys/class/powercap/intel-rapl:0'), ('psys', '/sys/class/powercap/intel-rapl:1'), ('core', '/sys/class/powercap/intel-rapl:0:0'), ('uncore', '/sys/class/powercap/intel-rapl:0:1')]
N = int(sys.argv[1]) if len(sys.argv) > 1 else 10
usable = []
for n, p in doms:
    try: usable.append((n, p, rd(p + '/energy_uj'), rd(p + '/max_energy_range_uj')))
    except Exception as e: print(f'{n}: 읽기 실패 ({e.__class__.__name__}: {e})')
if not usable: sys.exit(2)
print('도메인:', [(n, f'max_range={m}') for n, p, e, m in usable])
prev = {n: (e, time.monotonic_ns()) for n, p, e, m in usable}; wraps = {n: 0 for n, *_ in usable}; series = {n: [] for n, *_ in usable}; tot = {n: 0 for n, *_ in usable}; t0 = time.monotonic_ns()
for i in range(N):
    time.sleep(1.0)
    for n, p, _, m in usable:
        e = rd(p + '/energy_uj'); now = time.monotonic_ns(); pe, pt = prev[n]
        d = e - pe
        if d < 0: d += m; wraps[n] += 1
        series[n].append(d / ((now - pt) / 1e3)); tot[n] += d; prev[n] = (e, now)   # µJ / µs = W
elapsed = (time.monotonic_ns() - t0) / 1e9
for n, *_ in usable:
    s = series[n]
    print(f'{n}: 실제 측정 {elapsed:.3f} s, 평균 {tot[n] / 1e6 / elapsed:.3f} W, 구간별 min {min(s):.3f} / max {max(s):.3f} W, 순환 {wraps[n]}회, 구간값 {[round(x, 2) for x in s]}')
print('※ 1초 구간 평균이다. PL2 창(약 2.4 ms) 수준의 피크는 측정되지 않는다.')
