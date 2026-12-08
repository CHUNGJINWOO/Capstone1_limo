#!/usr/bin/env python3
"""D5 분산 실행 사전 점검(읽기 전용; 어떤 서비스도 시작·종료하지 않고 호스트 설정도 바꾸지 않는다).
각 항목은 PASS / FAIL / BLOCKED(근거 없음·조건 미충족) / SKIP(해당 단계 아님). 하나라도 FAIL 이면 실행 금지, BLOCKED 는 사용자 결정 전 진행 금지.
사용: d5_preflight.py [--stage lab|field] [--mtu-iface tailscale0] [--json out.json]
 lab   = 노트북 격리 환경(가상망). field = 실제 두 호스트(Tailscale)에서 시계·MTU·잔류 프로세스를 요구한다. 실차 모터 구동 승인과는 무관하다(이 도구는 승인을 만들지 않는다).
점검 근거: D1 보고(MTU 1280 → maxMessageSize ≤ 1200), CP-G08(계약 해시 고정), D3 D5_HANDOFF(포트·SHM 분리), 하네스·다른 에이전트 프로세스 보호(종료하지 않고 *보고만*)."""
import argparse, glob, json, os, re, shutil, subprocess, sys
from pathlib import Path
D2 = Path(__file__).resolve().parents[1]; REPO = D2.parents[1]
DIST = REPO.parent / 'Capstone1_limo_distributed_20261126'
res = []
def add(name, status, detail=''): res.append({'check': name, 'status': status, 'detail': detail}); print(f'[{status:7}] {name} {detail}')
def sh(cmd): 
    try: return subprocess.run(cmd, capture_output=True, text=True, timeout=15).stdout
    except Exception as e: return ''
ap = argparse.ArgumentParser(); ap.add_argument('--stage', default='lab'); ap.add_argument('--mtu-iface', default='tailscale0'); ap.add_argument('--json'); a = ap.parse_args()
# 1 Edge Gate 설치본 해시(CP-G08): 시험 때 기록한 매니페스트와 같은가
man = D2 / 'logs' / 'edge_install_manifest_before.sha256'
if man.exists():
    bad = 0
    for l in man.read_text().splitlines():
        h, p = l.split(None, 1); f = DIST / 'capstone_ws/install/dist' / p.strip()
        if not f.exists() or sh(['sha256sum', str(f)]).split()[0:1] != [h]: bad += 1
    add('edge_gate_install_matches_recorded_manifest', 'PASS' if not bad else 'FAIL', f'{bad} of {len(man.read_text().splitlines())} files differ (claude-01 이 재빌드했다면 계약 변경 — 재시험 필요)')
else: add('edge_gate_install_matches_recorded_manifest', 'BLOCKED', 'manifest 없음')
# 2 결합 XML: maxMessageSize+28(UDP+IP) ≤ 경로 MTU, heartbeat 100 ms
xml = (D2 / 'config/fastdds_d2_combined_mtu1200.xml').read_text(); mms = int(re.search(r'<maxMessageSize>(\d+)', xml).group(1)); hb = re.search(r'heartbeatPeriod><sec>0</sec><nanosec>(\d+)', xml)
add('xml_max_message_size_1200_and_hb100', 'PASS' if mms <= 1200 and hb and int(hb.group(1)) == 100000000 else 'FAIL', f'maxMessageSize={mms} hb_ns={hb and hb.group(1)}')
# 3 경로 MTU
mt = re.search(r'mtu (\d+)', sh(['ip', '-o', 'link', 'show', a.mtu_iface]))
if mt: m = int(mt.group(1)); add('path_mtu_fits_rtps', 'PASS' if mms + 28 <= m else 'FAIL', f'{a.mtu_iface} mtu={m}, rtps+28={mms + 28}')
else: add('path_mtu_fits_rtps', 'BLOCKED' if a.stage == 'field' else 'SKIP', f'{a.mtu_iface} 없음(lab 단계는 veth MTU 1280 가정)')
# 4 시계 근거(두 호스트): chrony 또는 timesyncd — 근거 없으면 D3 session.connected 를 열 수 없다
if a.stage == 'field':
    c = sh(['chronyc', 'tracking']); t = sh(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value']).strip()
    off = re.search(r'System time\s*:\s*([\d.]+) seconds', c)
    add('clock_basis_two_hosts', 'PASS' if off and float(off.group(1)) < 0.05 else 'BLOCKED', f'chrony System time offset={off and off.group(1)} s, NTPSynchronized={t or "?"} (Edge 쪽 값은 LIMO 에서 별도 확인 — 둘 다 필요)')
else: add('clock_basis_two_hosts', 'SKIP', 'lab: 같은 호스트 시계(assume_synced 시험 전용)')
# 5 D3 최종본 해시(소스 변경 감지)
d3 = REPO / 'local_data/temporary/d3_central_audit_20261127/repo/experiments'; d3d = next(iter(glob.glob(str(d3 / 'd3-central-mvp--*'))), None)
if d3d and Path(d3d, 'source-d3-final.sha256').exists():
    bad = 0; n = 0
    for l in Path(d3d, 'source-d3-final.sha256').read_text().splitlines():
        p = l.split(None, 1)
        if len(p) != 2: continue
        n += 1; f = Path(d3d, p[1].strip().lstrip('*'))
        if not f.exists() or sh(['sha256sum', str(f)]).split()[0:1] != [p[0]]: bad += 1
    add('d3_final_sources_match_recorded_hashes', 'PASS' if not bad else 'FAIL', f'{bad}/{n} differ')
else: add('d3_final_sources_match_recorded_hashes', 'BLOCKED', 'D3 최종본 경로/해시 목록 없음')
# 6 포트·DDS 충돌: Discovery Server 11811, 도메인 220/221 UDP 포트 대역
ss = sh(['ss', '-lunH']); busy = [p for p in ('11811',) if re.search(r':' + p + r'\b', ss)]
add('discovery_server_port_free', 'PASS' if not busy else 'FAIL', f'in use: {busy}')
# 7 잔류 writer/프로세스: 종료하지 않고 보고만(다른 에이전트 프로세스 보호)
ps = sh(['ps', '-eo', 'pid,etimes,args']); names = ('edge_command_gate', 'fast-discovery-server', 'limo_base', 'stall_detector_node', 'motion_watchdog', 'rmw_zenohd')
found = [l.strip()[:110] for l in ps.splitlines() if any(n in l for n in names) and 'd5_preflight' not in l]
add('no_residual_edge_or_safety_processes', 'PASS' if not found else ('FAIL' if a.stage == 'field' else 'BLOCKED'), f'{len(found)} found: {found[:4]} (이 도구는 종료하지 않는다 — 소유 확인 후 사람이 정리)')
# 8 모터 경로 차단 확인: 노트북 격리 단계에서는 모터 드라이버가 떠 있으면 안 된다
drv = [l for l in ps.splitlines() if re.search(r'limo_base|limo_driver|/cmd_vel\b', l) and 'd5_preflight' not in l]
add('no_motor_driver_process_in_lab', 'PASS' if not drv or a.stage == 'field' else 'FAIL', f'{len(drv)} matches' if a.stage == 'lab' else 'field 단계: 구동 승인은 별도 단계(이 점검은 판단하지 않음)')
# 9 PointCloud 원본 전송 금지: 구성 XML·launch 에 /camera/depth/points 를 호스트 간 링크로 내보내는 설정이 없는가(정적 검사)
hit = [str(p) for p in glob.glob(str(D2 / 'config/*.xml')) + glob.glob(str(D2 / 'scripts/d2_central_staging_node.py')) if re.search(r'/camera/depth/points', Path(p).read_text())]
add('raw_pointcloud_not_on_network_config', 'PASS' if not hit else 'FAIL', f'{hit}')
# 10 실차 안전 미검증 항목(항상 BLOCKED 로 표시 — 해소 전 구동 금지)
for k in ('stm32_independent_stop', 'physical_estop_verified', 'power_event_root_cause'): add(k, 'BLOCKED', '미검증 유지(월요일 구동 전 별도 입회·승인 필요)')
out = {'stage': a.stage, 'summary': {s: sum(1 for r in res if r['status'] == s) for s in ('PASS', 'FAIL', 'BLOCKED', 'SKIP')}, 'results': res}
print(json.dumps(out['summary'])); 
if a.json: Path(a.json).write_text(json.dumps(out, ensure_ascii=False, indent=1))
sys.exit(1 if out['summary']['FAIL'] else 0)
