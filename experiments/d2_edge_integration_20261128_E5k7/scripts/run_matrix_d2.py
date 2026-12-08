#!/usr/bin/env python3
"""D2 결합 미들웨어 행렬. D1이 권고한 조합을 *한 구성으로 합쳐* 처음 검증한다(추가 연구 아님):
  Fast DDS(기존 RMW) + 기존 Discovery Server(DS=1, 멀티캐스트 경로 없음) + UDP maxMessageSize 1200 B(MTU 1280) + Depth Reliable/KeepLast 2 +
  heartbeat 100 ms 튜닝 + Zstd3(기본)/Zstd1/RVL 선택. 실제 H107 프레임·D1 도구(d1_edge2/d1_central2/d1_analyze2)를 그대로 재사용한다.
조건 6종(정상·손실 2 %·지연 20 ms+손실 5 %·10 Mbit 제한·2 s/8 s 단절) × 반복 3(A 구성). 성능(CPU) 측정이 D3 검증과 겹치지 않도록
 모든 프로세스를 코어 12-23 에 고정하고, 실행 동안 PERF_WINDOW.lock 을 만든다(합의: Claude-01 의 D3 검증은 코어 0-11 + 이 파일을 보면 대기).
각 실행은 새 폴더(덮어쓰기 금지), 실패는 기록, 자동 재시도 없음. 패킷 캡처(CAPTURE)는 반복 1 에서만 켜 CPU 측정(반복 2·3)을 깨끗하게 둔다.
사용: source /opt/ros/humble/setup.bash; FRAMES_NPZ=... run_matrix_d2.py <새 출력 폴더> [세트: A(주력) C(코덱 대안) B(발견 방식 대조)]"""
import json, os, subprocess, sys, time
from pathlib import Path
HERE = Path(__file__).resolve().parent; D2 = HERE.parent; D1S = D2.parent / 'd1_depth_codec_20261127_C7d2' / 'scripts'
sys.path.insert(0, str(D1S)); from d1_analyze2 import analyze2
out = Path(sys.argv[1]); sets = sys.argv[2] if len(sys.argv) > 2 else 'ACB'
if out.exists(): sys.exit(f'{out} exists')
out.mkdir(parents=True)
LOCK = Path.home() / 'school/2026-2/Capstone1_limo/local_data/temporary/d3_central_audit_20261127/PERF_WINDOW.lock'
PLOG = D2 / 'logs' / 'perf_window.log'
NETEM = {'normal': ('none', 0), 'loss2': ('loss 2%', 0), 'delay20_loss5': ('delay 20ms 5ms loss 5%', 0), 'rate10m': ('rate 10mbit', 0), 'outage2s': ('none', 2), 'outage8s': ('none', 8)}
XML = str(D2 / 'config' / 'fastdds_d2_combined_mtu1200.xml')
base = {'DS': '1', 'DEPTH_QOS': 'rel', 'DEPTH_KL': '2', 'MTU': '1280', 'XML_OVERRIDE': XML}
jobs = []
if 'A' in sets:
    for rep in (1, 2, 3):
        for cond in NETEM: jobs.append((f'A__combined_zstd3__{cond}__r{rep}', cond, 'zstd3', dict(base), rep == 1))
if 'C' in sets:
    for codec in ('zstd1', 'rvl'):
        for cond in ('loss2', 'delay20_loss5', 'outage8s'): jobs.append((f'C__combined_{codec}__{cond}__r1', cond, codec, dict(base), False))
if 'B' in sets:   # 발견 방식 대조: 같은 결합 구성에서 Discovery Server 대신 단순(멀티캐스트) 발견 — DS 가 결과에 미치는 영향 확인
    jobs.append(('B__combined_zstd3_simpleDiscovery__loss2__r1', 'loss2', 'zstd3', dict(base, DS='0'), False))
def plog(msg):
    with open(PLOG, 'a') as f: f.write(f'{time.strftime("%Y-%m-%dT%H:%M:%S%z")} {msg}\n')
try: LOCK.write_text(f'D2 perf window pid={os.getpid()} out={out}\n'); plog(f'LOCK created for {out.name}')
except OSError as e: plog(f'LOCK create failed {e!r}')
runs = []; t_all = time.time()
try:
    for name, cond, codec, env, cap in jobs:
        netem, outage = NETEM[cond]; dur = 30 if outage else 15; d = out / name
        e = dict(os.environ, CAPTURE='1' if cap else '0', **env)
        e['LOADAVG_BEFORE'] = open('/proc/loadavg').read().split()[0]
        try:
            subprocess.run([str(HERE / 'd2_vnet_run.sh'), 'fastrtps', 'fastrtps', netem, str(dur), str(outage), str(d), codec], capture_output=True, text=True, timeout=300, env=e, stdin=subprocess.DEVNULL)
            m = analyze2(d, codec); ok = True
            if not list(d.glob('central_*.txt')) or not list(d.glob('pub_*.txt')): ok = False; m['error'] = '발행기/감시기 로그 없음 — 무효'
        except Exception as ex: m, ok = {'error': repr(ex)}, False
        runs.append(dict(name=name, cond=cond, codec=codec, env={k: v for k, v in env.items() if k != 'XML_OVERRIDE'}, loadavg=e['LOADAVG_BEFORE'], ok=ok, metrics=m)); json.dump(runs, open(out / 'runs.json', 'w'), indent=1)
        dp = (m.get('topics') or {}).get('/depth', {}).get('windows', {}); w = dp.get('STEADY') or dp.get('POST') or {}
        print(f'{time.time() - t_all:6.0f}s {name:52} ok={ok} usable%={w.get("usable_pct")} loss%={w.get("loss_pct")} p99={(w.get("age_ms") or {}).get("p99")} load={e["LOADAVG_BEFORE"]}', flush=True)
finally:
    try: LOCK.unlink(); plog(f'LOCK removed after {out.name} ({len(runs)} runs)')
    except OSError as e: plog(f'LOCK remove failed {e!r}')
print('MATRIX_D2_DONE', len(runs), 'runs', sum(1 for r in runs if not r['ok']), 'failed', flush=True)
