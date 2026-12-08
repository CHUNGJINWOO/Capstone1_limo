#!/usr/bin/env python3
"""12-01~02 실차 기록의 구간별 온도·부하 비교(읽기 전용). 0.2 s 계측 파일(power_*.jsonl)을 합쳐 시각 구간별로 요약한다.
학습 메모: x86_pkg_temp는 순간값이다. 구간마다 중앙값·상위 백분위·85 °C 이상 비율을 함께 본다. 구간 길이·초기 온도가 달라
서로 다른 조건의 원인 비교는 아직 아니다(기능 분리 시험이 필요).
"""
import datetime
import glob
import json
import statistics as st

B = 'local_data/raw_results/limo_runs/'
files = (glob.glob(B + '20261202_field_power_final/more/power_*.jsonl') + glob.glob(B + '20261201_field_onboard_l01/power_l01_*.jsonl')
         + glob.glob(B + '20261202_field_power_final/power_l02_*.jsonl'))
P, seen = [], set()
for f in files:
    for line in open(f):
        if line.endswith('\n'):
            r = json.loads(line)
            if 't' in r and round(r['t'], 1) not in seen:
                seen.add(round(r['t'], 1))
                P.append(r)
P.sort(key=lambda r: r['t'])
ep = lambda s: datetime.datetime.strptime(s, '%Y-%m-%d %H:%M:%S').timestamp()
W = [('DIST tf3 (nobase Edge)', '2026-12-01 23:16:12', '2026-12-01 23:20:55'), ('DIST tf4 (nobase Edge)', '2026-12-01 23:24:45', '2026-12-01 23:26:16'),
     ('ONB l01 sensors', '2026-12-01 23:30:35', '2026-12-01 23:33:00'), ('ONB l01 +SLAM/EKF', '2026-12-01 23:33:00', '2026-12-01 23:37:30'),
     ('ONB l01 +Depth/Nav2', '2026-12-01 23:37:30', '2026-12-01 23:41:30'), ('ONB l02 full+web', '2026-12-01 23:51:35', '2026-12-02 00:10:06'),
     ('idle', '2026-12-02 00:11:30', '2026-12-02 00:16:00'), ('DIST A (29Hz depth)', '2026-12-02 00:17:35', '2026-12-02 00:19:47'),
     ('DIST B5 (part)', '2026-12-02 00:24:28', '2026-12-02 00:25:03')]
print(f"{'window':24} {'sec':>5} {'start':>5} {'med':>4} {'p90':>4} {'p99':>4} {'max':>4} {'>=80%':>6} {'>=85%':>6} {'t85_s':>6} {'load':>5} throttle")
for name, a, b in W:
    s = [r for r in P if ep(a) <= r['t'] < ep(b)]
    if not s:
        print(f'{name:24} no data')
        continue
    T = [int(r['temp']['x86_pkg_temp']) / 1000 for r in s]
    o = sorted(T)
    q = lambda p: o[min(len(o) - 1, int(p * len(o)))]
    first85 = next((round(r['t'] - s[0]['t']) for r, t in zip(s, T) if t >= 85), None)
    th = [r['throttle'] for r in s if r.get('throttle') is not None]
    span = s[-1]['t'] - s[0]['t']
    print(f"{name:24} {span:5.0f} {st.median(T[:25]):5.0f} {q(.5):4.0f} {q(.9):4.0f} {q(.99):4.0f} {o[-1]:4.0f} {100 * sum(t >= 80 for t in T) / len(T):6.1f} "
          f"{100 * sum(t >= 85 for t in T) / len(T):6.2f} {str(first85):>6} {st.median(r['load'] for r in s):5.2f} {(min(th), max(th)) if th else '미기록'}")
