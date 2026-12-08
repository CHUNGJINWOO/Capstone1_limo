#!/usr/bin/env python3
"""D1 가상망 1회 실행 폴더 분석 → metrics.json (원자료 불변). 기존 `analyze_vnet2.py` 의 지표 정의(Data Age=수신−stamp, stale, 복구, 백로그)를 따르되
센서 *메시지별* 판정(예산 표) + Depth 무결성 + 제어 메시지(/ctrl) 방향(Central→Edge) + '안전 재무장 가능 시각'을 더했다.
**예산(ms)은 이 *비교 분석용* 임계값**이다(운영 Gate 값 아님; Gate 센서 timeout 0.38 s 는 depth 에만 참고로 맞춤): imu 100, odom 200, scan 300, depth 380, ctrl 200.
재무장 가능 시각 = 링크 복구(up) 뒤, {scan, odom, depth(있으면), ctrl} *모두*가 신선한(Age ≤ 예산) 표본 3개 연속을 받은 최초 시각 − up.
 (미들웨어 *전달* 관점의 하한이다. 실제 Edge Gate 재무장은 여기에 새 세션·로컬 reset·새 주행 승인이 더해진다 — 자동 재무장 금지 원칙은 변하지 않음.)
사용: d1_analyze.py <실행 폴더> <depth 모드>"""
import csv, json, math, statistics, sys
from collections import defaultdict
from pathlib import Path
BUDGET = {'/imu': 100, '/odom': 200, '/scan': 300, '/depth': 380, '/ctrl': 200}
PER = {'/imu': 0.01, '/odom': 0.02, '/scan': 0.1, '/depth': 1 / 15, '/ctrl': 0.05}
def q(v, p): v = sorted(v); return round(v[min(len(v) - 1, int(p * len(v)))], 2) if v else None
def analyze(run: Path, depth: str) -> dict:
    sent = eval((run / 'pub.txt').read_text().split('sent=', 1)[1].split('}', 1)[0] + '}') if 'sent=' in (run / 'pub.txt').read_text() else {}
    cs = [l for l in (run / 'central.txt').read_text().splitlines() if 'ctrl_sent=' in l]
    sent['ctrl'] = int(cs[-1].split('ctrl_sent=')[1].split()[0]) if cs else 0
    dec_p50 = float(cs[-1].split('depth_decode_ms_p50=')[1].split()[0]) if cs and 'depth_decode_ms_p50=' in cs[-1] else None
    ev = {}
    for l in (run / 'link_events.txt').read_text().splitlines():
        k, t = l.split(); ev[k] = float(t)
    rows = defaultdict(list)
    for f in ('samples_central.csv', 'samples_edge.csv'):
        if (run / f).exists():
            for r in csv.DictReader(open(run / f)):
                if r['topic'] != '/tf_static': rows[r['topic']].append((int(r['k']), float(r['stamp']), float(r['recv']), r['ok'] == '1'))
    out = {'depth_mode': depth, 'link_events': ev, 'topics': {}}
    topics = ['/scan', '/imu', '/odom', '/ctrl'] + (['/depth'] if depth != 'none' else [])
    ready_times = []
    for tp in topics:
        kf = (lambda x: math.floor(x + 1e-6)) if tp == '/depth' else (lambda x: int(round(x)))   # Edge 가 depth 순번을 floor 로 매긴다
        per, bud = PER[tp], BUDGET[tp]; rs = sorted(rows.get(tp, []), key=lambda r: r[2]); ks = [r[0] for r in rs]; uniq = set(ks)
        n_sent = sent.get(tp.strip('/'), 0)
        age = [(r[2] - r[1]) * 1e3 for r in rs]; gaps = [(rs[i][2] - rs[i - 1][2]) * 1e3 for i in range(1, len(rs))]
        mx, reorder = -1, 0
        for k in ks:
            if k < mx: reorder += 1
            mx = max(mx, k)
        t = {'sent': n_sent, 'delivered': len(uniq), 'loss_pct': round(100 * (n_sent - len(uniq)) / n_sent, 2) if n_sent else None, 'duplicates': len(ks) - len(uniq), 'reordered': reorder,
             'content_or_integrity_fail': sum(1 for r in rs if not r[3]), 'budget_ms': bud,
             'age_ms': {'p50': q(age, .5), 'p95': q(age, .95), 'p99': q(age, .99), 'max': q(age, 1.0)},
             'stale_over_budget': sum(1 for a in age if a > bud),
             'jitter_ms': {'p95': q([abs(g - per * 1e3) for g in gaps], .95), 'p99': q([abs(g - per * 1e3) for g in gaps], .99)}, 'max_gap_ms': round(max(gaps), 1) if gaps else None}
        if 'down' in ev and 'up' in ev:
            down, up = ev['down'], ev['up']; after = [r for r in rs if r[2] >= up]
            fresh = [r for r in after if (r[2] - r[1]) * 1e3 <= bud]; old = [r for r in after if (r[2] - r[1]) * 1e3 > bud]
            run3 = None; streak = 0
            for r in after:
                streak = streak + 1 if (r[2] - r[1]) * 1e3 <= bud else 0
                if streak >= 3: run3 = r[2]; break
            t['outage'] = {'first_fresh_ms': round((fresh[0][2] - up) * 1e3, 1) if fresh else None, 'backlog_stale_after_up': len(old), 'backlog_flush_ms': round((old[-1][2] - up) * 1e3, 1) if old else 0.0,
                           'three_fresh_ms': round((run3 - up) * 1e3, 1) if run3 else None,
                           'outage_lost': len({k for k in range(kf(down / per), kf(up / per) + 1)} - uniq)}
            ready_times.append(run3)
        out['topics'][tp] = t
    if ready_times:
        out['rearm_delivery_ready_ms'] = round((max(ready_times) - ev['up']) * 1e3, 1) if all(ready_times) else None
    try:
        b = json.loads((run / 'link_before.json').read_text()); a = json.loads((run / 'link_after.json').read_text()); st = lambda d: d['edge'][0]['stats64']; dt = a['t'] - b['t']
        etx, erx = st(a)['tx']['bytes'] - st(b)['tx']['bytes'], st(a)['rx']['bytes'] - st(b)['rx']['bytes']
        out['bandwidth'] = {'window_s': round(dt, 2), 'edge_to_central_kbit_s': round(etx * 8 / dt / 1e3, 1), 'central_to_edge_kbit_s': round(erx * 8 / dt / 1e3, 1), 'total_kbit_s': round((etx + erx) * 8 / dt / 1e3, 1)}
    except Exception as e: out['bandwidth'] = {'error': repr(e)}
    res = defaultdict(lambda: {'cpu': [], 'rss': []})
    if (run / 'proc.csv').exists():
        for r in csv.DictReader(open(run / 'proc.csv')):
            if int(r['pids']) > 0: res[r['name']]['cpu'].append(float(r['cpu_pct'])); res[r['name']]['rss'].append(float(r['rss_mb']))
    out['resources'] = {k: {'cpu_mean': round(statistics.mean(v['cpu']), 1), 'cpu_max': max(v['cpu']), 'rss_max_mb': max(v['rss'])} for k, v in res.items() if v['cpu']}
    out['central_depth_decode_ms_p50'] = dec_p50
    (run / 'metrics.json').write_text(json.dumps(out, indent=1)); return out
if __name__ == '__main__': print(json.dumps(analyze(Path(sys.argv[1]), sys.argv[2]), indent=1, ensure_ascii=False))
