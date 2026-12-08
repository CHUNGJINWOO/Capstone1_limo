#!/usr/bin/env python3
"""[Claude-04] 읽기 전용(시뮬): slam_toolbox 2.6.10 shouldProcessScan의 이동 조건(직전 처리 스캔에서 odom 병진 ≥ sqrt(0.8)*0.2 m,
0.5 s 간격; 방향은 보지 않음)을 LiDAR odom 기록에 다시 적용해 '마지막으로 처리될 수 있었던 시점'을 추정하고, 그 뒤의 변화를 센다.
근사다: 처리 시각은 odom 표본 시각이며 실제 스캔 도착·TF 지연은 반영하지 않는다. 사용: python3 -B gate_replay.py <reval_v85 폴더>"""
import bisect, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
deg = math.degrees
LIM2, DT = 0.8 * 0.2 * 0.2, 0.5
print('run              save | last possible scan t(s) | since then: odom_turn gt_turn (abs sum) net_odom_err | d_corr | yerr then -> at end')
for run in sorted((ROOT / 'runs').iterdir()):
    bf = run / 'cli_save' / 'before.json'
    if not bf.is_file():
        continue
    load = lambda n: [[float(v) for v in x.split(',')][:4] for x in (run / n).read_text().split()]
    gt, od = load('gt.csv'), load('odom_lidar.csv')
    gk, ok = [r[0] for r in gt], [r[0] for r in od]
    near = lambda a, k, t: a[min(bisect.bisect_left(k, t), len(a) - 1)]
    states = {}
    for x in (run / 'automap_gate_log.jsonl').read_text().splitlines():
        e = json.loads(x)
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    t0 = states['RUNNING']
    pose = []
    for x in (run / 'driver_topics.jsonl').read_text().splitlines():
        d = json.loads(x)
        if d['topic'] == 'gate':
            p = (d['data'].get('localization') or {}).get('pose')
            if p:
                pose.append((d['t'], p))
    t_end = pose[-1][0]
    last = od[0]
    for r in od[1:]:
        if r[0] > t_end:
            break
        if r[0] - last[0] >= DT and (r[1] - last[1]) ** 2 + (r[2] - last[2]) ** 2 >= LIM2:
            last = r
    tl = last[0]
    tl_after = min(tl + 2.0, t_end)                      # 처리 뒤 보정이 TF에 반영될 2 s 뒤부터 센다
    seg = [r for r in od if tl_after <= r[0] <= t_end]
    turn_o = sum(wrap(b[3] - a[3]) for a, b in zip(seg, seg[1:]))
    seg_g = [r for r in gt if tl_after <= r[0] <= t_end]
    turn_g = sum(wrap(b[3] - a[3]) for a, b in zip(seg_g, seg_g[1:]))
    abs_g = sum(abs(wrap(b[3] - a[3])) for a, b in zip(seg_g, seg_g[1:]))
    pk = [t for t, _ in pose]
    corr = lambda t: wrap(near_pose(t)[2] - near(od, ok, t)[3])
    near_pose = lambda t: pose[min(bisect.bisect_left(pk, t), len(pose) - 1)][1]
    yerr = lambda t: deg(wrap(near_pose(t)[2] - near(gt, gk, t)[3]))
    t_after = min(tl + 2.0, t_end)                       # 처리 뒤 보정이 TF에 반영될 시간
    s = json.loads(bf.read_text())['scores']
    print('%-16s %-4s | %6.1f of %6.1f | %7.1f %7.1f (%6.1f) %6.1f | %6.1f | %6.1f -> %6.1f'
          % (run.name, 'WEAK' if s['hit_fraction'] < 0.6 else 'ok', tl - t0, t_end - t0, deg(turn_o), deg(turn_g), deg(abs_g), deg(turn_o - turn_g),
             deg(wrap(corr(t_end) - corr(t_after))), yerr(t_after), yerr(t_end)))
