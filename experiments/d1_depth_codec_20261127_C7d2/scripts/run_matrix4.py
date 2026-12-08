#!/usr/bin/env python3
"""D1-2 행렬(vnet4): 원인 분석(E1~E3)·혼합 구성(M)·디코더 오류 내성(F). 각 실행은 새 netns·새 출력 폴더(덮어쓰기 금지), 실패 기록, 자동 재시도 없음.
E1 크기 스윕(BestEffort): RMW{fastrtps,fastrtps_tuned,cyclonedds} × 코덱{zstd3,rvl,lz4,raw} × 손실{없음,0.5%,2%} — 샘플 크기·패킷 수와 손실의 관계
E2 Reliable(KeepLast 2) : 같은 RMW × {zstd3,raw} × 손실{0.5%,2%}                              — 재전송이 프레임 손실을 줄이는 대신 Age 를 늘리는가
E3 패킷 구성 반대 시험  : Fast DDS UDP maxMessageSize 1400(MTU 안) / Cyclone MaxMessageSize 65500(큰 데이터그램)  — IP 단편화 가설 검증
M  용도별 혼합          : (ctl=cyclonedds,depth=zenoh)·(ctl=zenoh,depth=cyclonedds) × 6 조건 × 2회   — 단일 구성(run02 세트 A)과 같은 조건
F  디코더 오류 내성     : 손상 10 % × 정책{safe,strict} × 코덱{zstd3,lz4,rvl}(Cyclone, 정상 링크)      — Central 생존·오수용·오폐기
R=E6(Reliable Depth)·E5 보완, H=E5(MTU 1280), G=E4(IP 재조립 한도·타임아웃, private netns 한정). 사용: source /opt/ros/humble/setup.bash; FRAMES_NPZ=... run_matrix4.py <새 출력 폴더> [세트 문자열 기본 EMF]"""
import json, os, subprocess, sys, time
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from d1_analyze2 import analyze2
HERE = Path(__file__).resolve().parent; CFG = HERE.parent / 'config'; out = Path(sys.argv[1]); sets = sys.argv[2] if len(sys.argv) > 2 else 'EMF'
if out.exists(): sys.exit(f'{out} exists')
out.mkdir(parents=True)
NETEM = {'none': ('none', 0), 'loss0.5': ('loss 0.5%', 0), 'loss2': ('loss 2%', 0), 'delay20_loss5': ('delay 20ms 5ms loss 5%', 0), 'rate10m': ('rate 10mbit', 0), 'outage2s': ('none', 2), 'outage8s': ('none', 8), 'normal': ('none', 0)}
jobs = []   # (이름, rmw_ctl, rmw_depth, netem키, depth, 환경)
if 'E' in sets:
    for rmw in ('fastrtps', 'fastrtps_tuned', 'cyclonedds'):
        for codec in ('zstd3', 'rvl', 'lz4', 'raw'):
            for ln in ('none', 'loss0.5', 'loss2'): jobs.append((f'E1__{rmw}__{codec}__{ln}', rmw, rmw, ln, codec, {}))
    for rmw in ('fastrtps', 'fastrtps_tuned', 'cyclonedds'):
        for codec in ('zstd3', 'raw'):
            for ln in ('loss0.5', 'loss2'): jobs.append((f'E2rel__{rmw}__{codec}__{ln}', rmw, rmw, ln, codec, {'DEPTH_QOS': 'rel'}))
    for ln in ('none', 'loss0.5', 'loss2'): jobs.append((f'E3mtu1400__fastrtps__zstd3__{ln}', 'fastrtps', 'fastrtps', ln, 'zstd3', {'XML_OVERRIDE': str(CFG / 'fastdds_udp_mtu1400.xml')}))
    jobs.append(('E3mtu1400rel__fastrtps__zstd3__loss2', 'fastrtps', 'fastrtps', 'loss2', 'zstd3', {'XML_OVERRIDE': str(CFG / 'fastdds_udp_mtu1400.xml'), 'DEPTH_QOS': 'rel'}))
    for ln in ('none', 'loss2'): jobs.append((f'E3large__cyclonedds__zstd3__{ln}', 'cyclonedds', 'cyclonedds', ln, 'zstd3', {'CYCLONE_URI': 'file://' + str(CFG / 'cyclone_large_msg.xml')}))
if 'G' in sets:   # E4: Fast DDS 기본 UDP 에서 커널 IP 재조립 한도(높임)·타임아웃(줄임)을 *private netns 안에서만* 바꿔 손실 변화를 본다
    for codec in ('zstd3', 'rvl', 'raw'):
        for ln in ('loss0.5', 'loss2'): jobs.append((f'E4ipfrag_hi256M_t3__fastrtps__{codec}__{ln}', 'fastrtps', 'fastrtps', ln, codec, {'IPFRAG_HIGH': str(256 << 20), 'IPFRAG_TIME': '3'}))
    jobs.append(('E4ipfrag_hi256M__fastrtps__raw__loss0.5', 'fastrtps', 'fastrtps', 'loss0.5', 'raw', {'IPFRAG_HIGH': str(256 << 20)}))
    jobs.append(('E4ipfrag_t3__fastrtps__raw__loss0.5', 'fastrtps', 'fastrtps', 'loss0.5', 'raw', {'IPFRAG_TIME': '3'}))
if 'H' in sets:   # E5: 경로 MTU 1280(실제 Tailscale 인터페이스 값; 가상 시험 기본은 1500) 소규모 — 기본 구성 vs IP 단편화 방지 구성. 패킷 캡처(pcap_lite)로 IP 조각 유무 확인
    for ln in ('none', 'loss2'):
        for name, rmw, env in (('fastrtps_default', 'fastrtps', {}), ('fastrtps_mtu1200', 'fastrtps', {'XML_OVERRIDE': str(CFG / 'fastdds_udp_mtu1200.xml')}),
                               ('cyclone_default', 'cyclonedds', {}), ('cyclone_frag1200', 'cyclonedds', {'CYCLONE_URI': 'file://' + str(CFG / 'cyclone_mtu1280.xml')}), ('zenoh_default', 'zenoh', {})):
            jobs.append((f'E5mtu1280__{name}__zstd3__{ln}', rmw, rmw, ln, 'zstd3', dict(env, MTU='1280')))
if 'R' in sets:   # E6: Depth Reliable(KeepLast 2) 를 핵심 조건에서 — 재전송이 프레임 손실을 줄이고 Age 를 얼마나 늘리는가. + E5 보완(Cyclone MaxMessageSize 1250)
    for cond in ('delay20_loss5', 'outage2s', 'outage8s', 'rate10m'):
        jobs.append((f'E6rel__cyclonedds__zstd3__{cond}', 'cyclonedds', 'cyclonedds', cond, 'zstd3', {'DEPTH_QOS': 'rel'}))
        jobs.append((f'E6rel__fastrtps_mtu1400__zstd3__{cond}', 'fastrtps', 'fastrtps', cond, 'zstd3', {'DEPTH_QOS': 'rel', 'XML_OVERRIDE': str(CFG / 'fastdds_udp_mtu1400.xml')}))
    for ln in ('none', 'loss2'): jobs.append((f'E5mtu1280__cyclone_msg1250__zstd3__{ln}', 'cyclonedds', 'cyclonedds', ln, 'zstd3', {'MTU': '1280', 'CYCLONE_URI': 'file://' + str(CFG / 'cyclone_mtu1280_msg1250.xml')}))
if 'M' in sets:
    for rep in (1, 2):
        for cond in ('normal', 'loss2', 'delay20_loss5', 'rate10m', 'outage2s', 'outage8s'):
            for (c, d) in (('cyclonedds', 'zenoh'), ('zenoh', 'cyclonedds')): jobs.append((f'M__ctl-{c}__depth-{d}__{cond}__r{rep}', c, d, cond, 'zstd3', {}))
if 'F' in sets:
    for codec in ('zstd3', 'lz4', 'rvl'):
        for pol in ('safe', 'strict'): jobs.append((f'F__{codec}__{pol}__none', 'cyclonedds', 'cyclonedds', 'none', codec, {'CORRUPT_PCT': '10', 'POLICY': pol}))
if os.environ.get('ONLY') == 'cyclone': jobs = [j for j in jobs if 'cyclonedds' in (j[1], j[2])]   # run01 에서 무효였던(Cyclone 프로세스가 안 뜬) 실행만 다시
if os.environ.get('ONLY_NAMES'): names = set(Path(os.environ['ONLY_NAMES']).read_text().split()); jobs = [j for j in jobs if j[0] in names]   # 실패·미실행 작업만 재실행(파일: 한 줄에 이름 하나)
runs = []; t_all = time.time()
for name, rc, rd, nk, depth, env in jobs:
    netem, outage = NETEM[nk]; dur = 30 if outage else 15; d = out / name; t0 = time.time()
    e = dict(os.environ, CAPTURE='1' if name.startswith('E') else '0', **env)
    try:
        subprocess.run([str(HERE / 'vnet4_run.sh'), rc, rd, netem, str(dur), str(outage), str(d), depth], capture_output=True, text=True, timeout=300, env=e, stdin=subprocess.DEVNULL)
        m = analyze2(d, depth); ok = True
        if not list(d.glob('central_*.txt')) or not list(d.glob('pub_*.txt')): ok = False; m['error'] = '발행기/감시기 로그 없음 — 프로세스가 기동하지 않음(무효)'   # 데이터 없는 실행을 성공으로 세지 않는다
    except Exception as ex:
        m, ok = {'error': repr(ex)}, False
    runs.append(dict(name=name, rmw_ctl=rc, rmw_depth=rd, netem=nk, depth=depth, env=env, ok=ok, metrics=m)); json.dump(runs, open(out / 'runs.json', 'w'), indent=1)
    dp = (m.get('topics') or {}).get('/depth', {}).get('windows', {}); w = dp.get('STEADY') or dp.get('POST') or {}
    print(f'{time.time() - t_all:6.0f}s {name:55} ok={ok} depth loss%={w.get("loss_pct")} usable%={w.get("usable_pct")} p99={(w.get("age_ms") or {}).get("p99")} crashed={m.get("central_crashed")}', flush=True)
print('MATRIX4_DONE', len(runs), 'runs', sum(1 for r in runs if not r['ok']), 'failed', flush=True)
