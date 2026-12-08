#!/usr/bin/env python3
"""시험 C 기록 분석(읽기 전용). 사용: analyze_C_run.py <로봇 run 폴더(노트북 사본)> <노트북 계측 폴더(*_power_thermal_C_*)>
출력: 전체 평균과 안정 구간 통계를 *별도로*, 필터 프로세스·스레드별 CPU, 온도·주파수·throttle, Data Age, READY, TF, USB, Boot ID,
XYZ 발행 대 필터 수신(동일 시간창), 오류 분류(기존 종료 오류 vs 새 오류)."""
import collections, csv, datetime, json, re, statistics as st, sys
RUN, LOG = sys.argv[1], sys.argv[2]
q = lambda a, p: sorted(a)[min(len(a) - 1, int(p * len(a)))]
print('== 1. CPU·온도·스레드 (guard 1 s 표본)')
g = [json.loads(l) for l in open(f'{RUN}/guard.jsonl')]; rec = [r for r in g if 'el_s' in r]
def blk(rs, label):
    if not rs: print(f'  [{label}] 표본 없음'); return
    sc = [r['sys_cpu_pct'] for r in rs]; fc = [r['filter_cores'] for r in rs]; tp = [r['pkg_temp_c'] for r in rs if r['pkg_temp_c'] is not None]
    print(f'  [{label}] n={len(rs)} 시스템CPU 평균 {st.mean(sc):.2f} 중앙 {st.median(sc):.2f} p95 {q(sc,.95):.1f} 최대 {max(sc):.1f}% | 필터 코어 평균 {st.mean(fc):.3f} 최대 {max(fc):.3f} | 패키지 온도 중앙 {st.median(tp):.1f} 최대 {max(tp):.1f} °C | 필터 스레드 수 {sorted({r["filter_threads"] for r in rs})}')
blk(rec, '전체(시작~끝)'); blk([r for r in rec if r['el_s'] >= 6], '시작 6 s 이후'); blk([r for r in rec if r['el_s'] >= 30], '안정 구간(30 s 이후)'); blk([r for r in rec if r['sys_cpu_pct'] < 10], '도구 스파이크(>=10%) 제외')
thr = collections.defaultdict(float)
for r in rec:
    for c, t, name in r['top_threads']: thr[(t, name)] += c / len(rec)
print('  스레드별 평균 CPU(코어, 상위):', sorted(((round(v, 3), k) for k, v in thr.items()), reverse=True)[:4])
spk = [(r['el_s'], r['sys_cpu_pct'], r['pkg_temp_c']) for r in rec if r['sys_cpu_pct'] >= 10 or (r['pkg_temp_c'] or 0) >= 70]; print('  스파이크 표본(el_s, sysCPU%, °C):', spk)
ge = [r for r in g if r.get('event') == 'GUARD_ABORT']; print('  guard 종료 기록:', ge, '| guard_abort.txt:', open(f'{RUN}/guard_abort.txt').read().strip() if __import__('os').path.exists(f'{RUN}/guard_abort.txt') else '없음')
print('== 2. 노트북 실시간 계측(0.5 s)')
rows = [json.loads(l) for l in open(f'{LOG}/samples.jsonl') if l.strip()]; ev = [r for r in rows if 'event' in r]; s = [r for r in rows if 'event' not in r]
print('  이벤트', [e['event'] for e in ev], '| Boot ID', {r['boot_id'] for r in s}, '| 표본', len(s))
t0, t1 = rec[0]['t'] - 1, rec[-1]['t'] + 1; run = [r for r in s if t0 <= r['t_wall'] <= t1]
if run:
    tot = [r['cpu_total_pct'] for r in run]; pk = [r['coretemp_c']['Package id 0'] for r in run]
    fp = [v / 1000 for r in run for k, v in r['freq_khz'].items() if int(k) < 8 and v]; fe = [v / 1000 for r in run for k, v in r['freq_khz'].items() if int(k) >= 8 and v]
    pcs = collections.defaultdict(list)
    for r in run:
        for k, v in r['cpu_pct_by_core'].items():
            if v is not None: pcs[int(k)].append(v)
    print(f'  시험 구간 n={len(run)} CPU 평균 {st.mean(tot):.2f} 중앙 {st.median(tot):.2f} 최대 {max(tot)}% | coretemp pkg 중앙 {st.median(pk):.1f} 최대 {max(pk)} °C | P코어 MHz 평균 {st.mean(fp):.0f} 최대 {max(fp):.0f}, E코어 평균 {st.mean(fe):.0f} 최대 {max(fe):.0f} | MemAvail 최소 {min(r["mem_avail_kb"] for r in run)//1024} MiB | throttle(pkg/core) {run[-1]["throttle"]["package_count"]}/{run[-1]["throttle"]["core_count_sum"]}')
    print('  코어별 평균 %', {k: round(st.mean(v), 1) for k, v in sorted(pcs.items())})
    agg = collections.defaultdict(float)
    for r in run:
        for p in r['procs_top']: agg[p['comm']] += p['cpu_pct'] / len(run)
    print('  프로세스 평균 CPU%(100=1코어):', sorted(((round(v, 1), k) for k, v in agg.items()), reverse=True)[:6])
usb = next((r['usb'] for r in reversed(s) if 'usb' in r), []); print('  USB:', [(u['dev'], u['id'], u['runtime_status']) for u in usb if u['id'].startswith('2bc5')])
k = open(f'{LOG}/kernel_live.log', errors='replace').read().strip().splitlines(); print('  커널 라이브 로그 줄', len(k), k[:3])
print('== 3. 필터 상태·지연·TF')
evs = []
for l in open(f'{RUN}/status_events.jsonl', errors='replace'):
    try: evs.append(json.loads(l.replace('\x00', '')))
    except Exception: pass
print('  상태 코드', dict(collections.Counter(e['code'] for e in evs)), '| 전환', [json.loads(l)['code'] for l in open(f'{RUN}/status_transitions.jsonl')])
rd = [e for e in evs if e['code'] == 'DEPTH_READY' and 'processing_sec' in e]
for kk in ('input_age_sec', 'output_age_sec', 'processing_sec'):
    a = [e[kk] * 1000 for e in rd]; print(f'  {kk} ms p50/p99/max {q(a,.5):.1f}/{q(a,.99):.1f}/{max(a):.1f}')
fs = list(csv.DictReader(open(f'{RUN}/filter_samples.csv')))
for t in ('/depth_obstacles/points', '/depth_obstacles/clearing_points'):
    v = [r for r in fs if r['topic'] == t]; sd = [int(r['steady_ns']) for r in v]; ag = [(int(r['recv_ros_ns']) - int(r['stamp_ns'])) / 1e6 for r in v]; gp = [(b - a) / 1e9 for a, b in zip(sd, sd[1:])]
    print(f'  {t}: {len(v)}건 {(len(v)-1)/((sd[-1]-sd[0])/1e9):.2f} Hz, 수신 Age p50/p99/max {q(ag,.5):.1f}/{q(ag,.99):.1f}/{max(ag):.1f} ms, 최대 간격 {max(gp):.3f} s')
tf = [l.split(',') for l in open(f'{RUN}/tf_lookups.csv').read().splitlines()[1:]]; print('  TF 조회', len(tf), '성공', sum(1 for x in tf if x[2] == '1'), {tuple(x[4:7]) for x in tf if x[2] == '1'})
print('== 4. XYZ 발행 대 필터 수신 — 동일 시간창')
xyz = []
for l in open(f'{RUN}/launch.log', errors='replace'):
    if '] XYZ,' in l:
        f = l.strip().split('XYZ,')[1].split(','); xyz.append(int(f[0]) + int(f[1]) / 1e9)
st_ev = [e for e in evs if 'tf_timing' in e]; a, b = st_ev[0], st_ev[-1]
ta, tb = a['recv_ros_ns'] / 1e9, b['recv_ros_ns'] / 1e9; lag = st.median(e['input_age_sec'] for e in rd)   # 프레임 stamp ≈ 수신시각 − 입력 Age
win = [x for x in xyz if ta - lag <= x <= tb - lag]; rcv = b['tf_timing']['received'] - a['tf_timing']['received']; att = b['tf_timing']['attempted'] - a['tf_timing']['attempted']; sup = b['tf_timing']['superseded'] - a['tf_timing']['superseded']
print(f'  창 [{ta:.3f}, {tb:.3f}] ({tb-ta:.1f} s, stamp 이동 {lag*1000:.0f} ms 보정): XYZ 발행 {len(win)}건 vs 필터 수신 Δreceived {rcv}건(차 {len(win)-rcv}), 처리 Δattempted {att}, 덮어씀 Δsuperseded {sup}')
print(f'  전체(창 다름, 참고): XYZ 발행 {len(xyz)} vs 필터 received {b["tf_timing"]["received"]}')
print('== 5. 오류 분류')
L = open(f'{RUN}/launch.log', errors='replace').read().splitlines(); errs = [l for l in L if '[ERROR]' in l or 'process has died' in l or 'egmentation' in l]
undecl = [l for l in errs if 'cannot undeclare' in l]; died = [l for l in errs if 'process has died' in l]; other = [l for l in errs if l not in undecl and l not in died]
import hashlib
hsh = hashlib.sha256('\n'.join(sorted(l.rsplit("] ", 1)[-1] for l in undecl)).encode()).hexdigest()[:8]
names = [re.search(r'\[([a-z_]+-\d)\]', l).group(1) for l in died]
print(f'  기존 종료 오류: undeclare {len(undecl)}건(항목 해시 {hsh}; 이전 시험들은 f0b518bf — 파일 해시와 다른 방식이므로 건수로 대조), 종료 중 process has died {names}')
print('  그 밖의 새 오류 줄:', other[:5] or '없음')
print('  종료 코드:', {f: open(f'{RUN}/{f}.txt').read().strip() for f in ('cleanup_exit', 'measure_exit', 'launch_exit', 'cpp_exit', 'params_exit')}, '| abort.txt:', open(f'{RUN}/abort.txt').read().strip() if __import__('os').path.exists(f'{RUN}/abort.txt') else '없음')
