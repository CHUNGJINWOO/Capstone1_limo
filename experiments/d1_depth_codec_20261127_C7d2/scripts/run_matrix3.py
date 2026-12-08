#!/usr/bin/env python3
"""D1 가상망 행렬: (Depth 형태 × RMW × 링크 조건 × 반복). 각 실행은 새 netns·새 프로세스·새 출력 폴더(덮어쓰기 금지), 실패도 기록하고 자동 재시도하지 않는다.
세트: A=zstd3(주 후보) 4 RMW×6 조건×3회 / B=none(제어·센서 간섭 기준: Depth 없음) 3 조건×2회 / C=raw(0.5 MB Image, 압축 필요성) 3 조건×2회 / D=rvl(코덱 비교) 2 조건×2회.
RMW 순서는 반복마다 회전(시간 변화·캐시 편향 완화). 사용: source /opt/ros/humble/setup.bash; FRAMES_NPZ=... run_matrix3.py <새 출력 폴더> [세트 문자열 기본 ABCD]"""
import json, os, subprocess, sys, time
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from d1_analyze import analyze
HERE = Path(__file__).resolve().parent; out = Path(sys.argv[1]); sets = sys.argv[2] if len(sys.argv) > 2 else 'ABCD'
if out.exists(): sys.exit(f'{out} exists — 새 폴더를 쓰세요(덮어쓰기 금지)')
out.mkdir(parents=True)
RMW = ['fastrtps', 'fastrtps_tuned', 'cyclonedds', 'zenoh']
CONDS = {'normal': ('none', 0), 'loss2': ('loss 2%', 0), 'delay20_loss5': ('delay 20ms 5ms loss 5%', 0), 'rate10m': ('rate 10mbit', 0), 'outage2s': ('none', 2), 'outage8s': ('none', 8)}
PLAN = {'A': ('zstd3', list(CONDS), 3), 'B': ('none', ['normal', 'loss2', 'outage2s'], 2), 'C': ('raw', ['normal', 'loss2', 'rate10m'], 2), 'D': ('rvl', ['normal', 'loss2'], 2)}
runs = []; t_all = time.time()
for s in sets:
    depth, conds, reps = PLAN[s]
    for rep in range(reps):
        order = RMW[rep % 4:] + RMW[:rep % 4]
        for cond in conds:
            netem, outage = CONDS[cond]; dur = 30 if outage else 15
            for rmw in order:
                d = out / f'{s}__{depth}__{rmw}__{cond}__r{rep + 1}'
                t0 = time.time()
                try:
                    r = subprocess.run([str(HERE / 'vnet3_run.sh'), rmw, netem, str(dur), str(outage), str(d), depth], capture_output=True, text=True, timeout=300)
                    m = analyze(d, depth); ok = True
                except Exception as e:  # 실패도 기록(삭제 안 함)
                    m, ok = {'error': repr(e)}, False
                runs.append(dict(set=s, depth=depth, rmw=rmw, cond=cond, rep=rep + 1, ok=ok, dir=d.name, metrics=m))
                od = (m.get('topics') or {}).get('/odom', {}); dp = (m.get('topics') or {}).get('/depth', {})
                print(f'{time.time() - t_all:6.0f}s {s} {depth:5} {rmw:14} {cond:13} r{rep + 1} ok={ok} odom p99={(od.get("age_ms") or {}).get("p99")} depth loss%={dp.get("loss_pct")} p99={(dp.get("age_ms") or {}).get("p99")} integ_fail={dp.get("content_or_integrity_fail")}', flush=True)
                json.dump(runs, open(out / 'runs.json', 'w'), indent=1)
print('MATRIX3_DONE', len(runs), 'runs', sum(1 for r in runs if not r['ok']), 'failed', flush=True)
