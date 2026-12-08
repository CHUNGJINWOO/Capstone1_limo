#!/usr/bin/env python3
"""[보고서 근거 2026-11-30 Claude-03] 원본 로그에서 근거를 찾아 대조하고 색인(md)을 만든다. 원본은 읽기만 하고 시험은 실행하지 않는다.
각 항목: 원본에 있어야 할 문구(정규식)와 정정 기록. 하나라도 없으면 그 항목은 SOURCE_MISMATCH이고 전체 종료값은 1이다.
'상태'는 원본의 PASS를 그대로 옮긴 것이 아니라 정정까지 반영해 사람이 정한 값이다. SUPPORTED도 적힌 조건에서만 성립한다.
색인의 해시는 생성 시점의 원본 파일을 가리킨다. 사용: evidence_index.py <새 출력 md>"""
import hashlib
import os
import re
import sys
from pathlib import Path

EXP = Path(__file__).resolve().parents[2]
N = 'd6_edge_nodrive_20261129_N4d2/logs/'
K = 'd5_integ_v3esmoke_20261130_K12s6/'
D7 = 'd7_integ_offline_20261130_B4x6/'
R = 'd5_dds_rootcause_20261130_R9x2/runs/'
# (번호, 주제, 상태, 수준, 쓸 수 있는 표현, 한계, [(원본, 정규식)], 정정 기록 [(파일, 정규식)])
ITEMS = [
 ('E01', '전체 Smoke(V3e)', 'FAIL', '가상망', 'normal 실행에서 정리 단계 충돌로 중단되어 Smoke 단계는 FAIL이다. 같은 실행의 Edge 시간선은 위반 0·불확실 0이다.', '첫 실행에서 중단돼 나머지 시나리오는 없다. 시간선이 정상이어도 Smoke 통과가 아니다.',
  [(K + 'evidence_smoke/k12a.summary.txt', r'(?m)^SMOKE_STAGE=FAIL$'), (K + 'evidence_smoke/k12a.summary.txt', r'EDGE_TIMELINE run=k12a-normal verdict=CLEAR .*"UNCERTAIN": 0, "VIOLATION": 0')], []),
 ('E02', 'D1 최소 재현', 'NOT_REPRODUCED', '격리(rclpy 단일 프로세스)', 'SIGINT 두 번 400회에서 rc −11은 0건이다(−2 347건). 한 번만 보낸 100회는 모두 rc 0이다.', '원인이 확정되지 않았고 수정 효과는 NOT VERIFIED다. −2는 다른 증상이다. 실제 Gate 시험은 이 항목에 넣지 않았다.',
  [(R + 'd1_base_double_a/summary.json', r'(?s)"n": 100.*"rc_counts": \{\s*"-2": 50,\s*"0": 50\s*\}'), (R + 'd1_base_double_b/summary.json', r'(?s)"n": 300.*"rc_counts": \{\s*"-2": 297,\s*"1": 1,\s*"0": 2\s*\}'),
   (R + 'd1_base_single_a/summary.json', r'(?s)"rc_counts": \{\s*"0": 100\s*\}')], [(D7 + 'docs/ADDENDUM_D1_CORRECTION_20261130.md', 'NOT VERIFIED')]),
 ('E03', 'Edge·Central 동시 수집(full)', 'SUPPORTED', '격리(두 netns)', '실제 LIMO bag의 /scan을 재생해 양쪽에 기록했다. 시계 근거가 없는 조건에서 동기된 것으로 표시하지 않았고 시험용 LAN 수신은 0이다.', '실제 Tailscale·센서·LIMO가 아니다. 시계가 맞은 full과 Central SLAM은 확인하지 않았다(지도 0건).',
  [(N + 'c10/result.txt', r'(?m)^PASS lan_silent_during_capture$'), (N + 'c10/result.txt', r'(?m)^PASS no_false_clock_sync$'), (N + 'c10/result.txt', r'central_bag_d3_state=\d+ map=0 '), (N + 'c10/result.txt', r'(?m)^RESULT CAPTURE_ISOLATED_PASS mode=full$')], []),
 ('E04', '링크 수집', 'SUPPORTED', '격리(두 netns)', '링크와 Edge 기록 양쪽에 /scan이 남았고 시험용 LAN 수신은 0이다.', '실제 링크의 지연·손실·처리량은 측정하지 않았다.',
  [(N + 'c11/result.txt', r'PASS link_bag_scan=[1-9]'), (N + 'c11/result.txt', r'(?m)^PASS lan_silent_during_capture$'), (N + 'c11/result.txt', r'(?m)^RESULT CAPTURE_ISOLATED_PASS mode=link$')], []),
 ('E05', '구동 토픽 끝점 0(양성 대조)', 'SUPPORTED', '격리', '대조 발행자와 Gate를 먼저 찾은 뒤 구동 토픽의 발행자·구독자가 0인지 확인했다(c10·c11·e1).', '조회한 ROS 그래프에만 해당한다. 무구동 안전의 증거는 물리적 모터 격리다.',
  [(N + x + '/result.txt', r"PASS \w*no_drive_endpoints\w*\(control=1 expected=\{'/d6/nodrive/gate_sink': 1\}") for x in ('c10', 'c11', 'e1')], []),
 ('E06', '이전 구동 끝점 0 결과(c1~c6·c8·c9·b2)', 'UNCERTAIN', '격리', '근거로 쓰지 않는다. 짧은 조회와 빈 출력을 통과로 센 잘못을 찾아 정정했고, c2·c6은 켜져 있던 발행자도 놓쳤다.', '원본에는 PASS가 남아 있다. 11-29의 v2·v3도 같은 방식이었다.',
  [(N + 'c2/result.txt', r'PASS no_endpoints_mid:/cmd_vel'), (N + 'b2/run/laptop_check.txt', r'PASS no_endpoints:/cmd_vel')],
  [(N + x + '/CORRECTION_ENDPOINT_CHECK.txt', 'UNCERTAIN') for x in ('c1', 'c2', 'c3', 'c4', 'c5', 'c6', 'c8', 'c9', 'b2')]),
 ('E07', 'S4 명령 순서와 거부 조건', 'SUPPORTED', '격리(노트북 작업공간으로 대신)', '묶음 g를 명령서 순서대로 실행했고, 음성 시험 4건(도메인 220·77 구독자, 발견 차단, 환경 미적용)을 모두 통과시키지 않았다.', 'LIMO의 패키지·장치에서는 실행하지 않았다. 이후 순서서에 추가된 명령은 포함하지 않는다.',
  [(N + 'e1/result.txt', p) for p in (r'PASS N1_', r'PASS N2_', r'PASS N3_\w+\(rc=2 RESULT UNCERTAIN', r'PASS N4_', r'(?m)^RESULT S4_SEQUENCE_PASS$')], []),
 ('E08', 'DDS 인터페이스 제한', 'SUPPORTED', '격리(두 netns)', '제한하지 않았을 때는 시험용 LAN으로 306,230바이트를 받았고, Tailscale+루프백으로 제한하자 0이었다.', '두 값은 서로 다른 실행(p3·p8)이다. 실제 Wi-Fi·Tailscale은 측정하지 않았다. 주소 하나만 허용 목록에 넣은 방식(p5)은 불합격이다.',
  [(N + 'p3/result.txt', r'INFO plain .*lan_rx_bytes=306230 '), (N + 'p8/result.txt', r'INFO restricted received=[1-9]\d* lan_rx_packets=0 lan_rx_bytes=0 '), (N + 'p8/result.txt', r'extra_addr=,127\.0\.0\.1'), (N + 'p5/result.txt', r'RESULT IFACE_RESTRICT_FAIL')], []),
 ('E09', 'Tailscale 주소 상실과 시작 때 부재', 'SUPPORTED', '격리', '주소가 사라져도 장치 안 수신은 474건으로 유지됐다. 시작 때 주소가 없으면 주소가 생긴 뒤에도 장치 밖 수신은 0건이었다(알려진 한계).', '실제 tailscaled 재시작이 아니다. 조건마다 1회 실행했다.',
  [(N + 'q4_addr_loss/result.txt', r'LOCAL .*total 474'), (N + 'q4_cold_start/result.txt', r'LOCAL .*total 474'), (N + 'q4_cold_start/result.txt', r'CENTRAL .*total 0(?!\d)')], []),
 ('E10', 'DDS 소켓 감사', 'SUPPORTED', '격리', '제한이 없을 때 위반 5건, 제한했을 때 0건을 찾았다.', '바인드 주소에 근거한 결과이며 패킷 캡처가 아니다. 같은 사용자의 프로세스만 본다.',
  [(N + 'a2/result.txt', r'INFO plain RESULT VIOLATION .*violations=5'), (N + 'a2/result.txt', r'INFO restricted RESULT DDS_SOCKETS_OK .*violations=0')], []),
 ('E11', '오프라인 SLAM 첫 실행(s1)', 'FAIL', '격리(실제 bag 재생)', '실패 사례로 쓴다. 자동 판정은 PASS였지만 점유 23셀로 지도가 거의 비어 FAIL로 정정했다.', '파일 저장과 복구 비교만으로 지도의 품질을 판정할 수 없음을 보여 준다.',
  [(N + 's1/result.txt', r'RESULT SLAM_OFFLINE_PASS'), (N + 's1/result.txt', r'occ_saved 23 ')], [(N + 's1/VERDICT_CORRECTION.txt', '맵핑 품질 FAIL')]),
 ('E12', '오프라인 SLAM·저장·복구(s4)', 'SUPPORTED', '격리(실제 bag 재생)', '빔 수를 맞춘 뒤 버린 스캔 경고 0, 점유 4,575셀이었고, 복구한 지도의 점유 셀은 저장본과 일치했다(Jaccard 1.0).', '지도가 실제 공간과 맞는지, 실시간 성능, 복구 후 맵핑은 확인하지 않았다. YAML 원점은 약 3 cm 반올림된다. s2·s3의 FAIL도 함께 남긴다.',
  [(N + 's4/result.txt', p) for p in (r'PASS no_rejected_scans', r'map_occupied_cells=4575', r'jaccard 1\.0000', r'WARN yaml_origin_rounding', r'RESULT SLAM_OFFLINE_PASS')] +
  [(N + x + '/result.txt', r'RESULT SLAM_OFFLINE_FAIL') for x in ('s2', 's3')], []),
 ('E13', '읽기 전용 웹 권한', 'SUPPORTED', '격리(실제 HTTP 서버)', '점검 35개를 통과했다. viewer는 상태를 읽을 수 있고 제어 POST 22건은 모두 거부됐다.', '2건은 기능이 꺼져서 난 409이며, 켜진 구성의 권한 거부는 코드로만 확인했다. 화면 표시와 실제 로봇 연결은 확인하지 않았다.',
  [(N + 'w3.console.log', r'RESULT WEB_READONLY_PASS fails=0 checks=35'), (N + 'w3.console.log', r'(?s)\A(?:(?!PASS R2_viewer_post_refused).)*(?:PASS R2_viewer_post_refused(?:(?!PASS R2_viewer_post_refused).)*){22}\Z'),
   (N + 'w3.console.log', r'PASS R3_no_side_effect'), (N + 'w3.console.log', r"R2_viewer_post_refused \S*distributed-op \(409"), (N + 'w3.console.log', r"R2_viewer_post_refused \S*visitor-links \(409")], []),
 ('E14', '격리 Gazebo z1', 'LIMITED', 'Gazebo(단일 호스트, Ackermann)', '약 23초에 STALL 래치로 탐색이 멈췄다. 참값 속도는 0인데 바퀴 속도는 0.18 m/s여서 실제로 막힌 것으로 판단했다.', '자동 맵핑 성공이 아니며 4륜 차동 V1의 성능 근거도 아니다. 가구와 접촉했다는 설명은 추정이다. 1회 실행.',
  [(N + 'z1/result.txt', r'"STALL_LATCHED": 1402'), (N + 'z1/result.txt', r'정확도 판정 아님')], [(N + 'z1/CORRECTION_STALL_20261130.txt', '제자리에서 회전하고 있었다"고 보고한 것은 틀렸다')]),
 ('E15', '장치 안 대용량 영상 기록', 'SUPPORTED', '격리(노트북)', '세 설정 모두 450장 중 448장을 기록했다. 현재 설정의 발행 CPU 시간은 4.2초로, 기본 설정(0.9초)의 약 4.7배다.', '가짜 영상으로 설정마다 1회 실행했다. LIMO의 CPU·USB·디스크 성능은 확인하지 않았다.',
  [(N + 'q5/result.txt', r'INFO default published=450 depth_recorded=448 color_recorded=448 .*publisher_cpu_s=0\.9'), (N + 'q5/result.txt', r'INFO link published=450 depth_recorded=448 color_recorded=448 .*publisher_cpu_s=4\.2'),
   (N + 'q5/result.txt', r'INFO linkall published=450 depth_recorded=448 color_recorded=448 ')], []),
 ('E16', '배포 묶음 소스 빌드(c)', 'SUPPORTED', '단위(노트북)', '묶음 c의 소스를 새로 빌드해 단위시험 73건을 실행했고 실패는 0이었다.', '현장용 묶음 g나 LIMO에서 빌드한 결과가 아니다.',
  [(N + 'k1/summary.txt', r'build_rc=0'), (N + 'k1/summary.txt', r'73 tests, 0 errors, 0 failures')], []),
 ('E17', '체크포인트 → 지도 등록 변환기', 'SUPPORTED', '단위(실제 MapRegistry, 임시 DB)', '격리 시험 체크포인트를 실제 등록 코드로 저장했고 모두 UNVERIFIED였다. 시험 10건을 통과했다.', '합성 센서로 만든 체크포인트다. HTTP 인증, 화면, 48 MB를 넘는 실제 파일은 확인하지 않았다. Anchor를 옮기지 않으므로 복구나 주행의 근거가 아니다. 아직 통합하지 않았다.',
  [(D7 + 'logs/test_checkpoint_export.u1.log', r'(?s)Ran 10 tests.*\nOK')], [(D7 + 'docs/ADDENDUM_CLAUDE05_DOCS_20261130.md', 'UNTRUSTED_VIEW_ONLY')]),
 ('E18', '재시작 판정 도구', 'SUPPORTED', '단위', '단위시험 9건을 통과했다. 판단할 근거가 부족하면 준비됨으로 판정하지 않는다.', '실제 tailscaled나 실차에서는 실행하지 않았다. 아직 통합하지 않았다.', [(D7 + 'logs/test_link_start_guard.u1.log', r'(?s)Ran 9 tests.*\nOK')], []),
 ('E19', '통합 후보 접수 검사기', 'SUPPORTED', '단위(실제 V3e 읽기)', '첫 시험에서 실제 V3e 해시 목록을 읽지 못하는 오류를 찾아 고쳤고, 다시 시험해 15건을 통과했다. V9t4로 되돌려 하트비트 검사를 약하게 하는 패치는 HOLD로 처리했다.', '코드의 안전성이나 로그의 진위는 판단하지 못한다. 시험 통과나 통합 승인이 아니다.',
  [(D7 + 'logs/test_candidate_intake.u1.log', r'FAILED \(errors=1\)'), (D7 + 'logs/test_candidate_intake.u2.log', r'(?s)Ran 15 tests.*\nOK')], []),
]
OPEN = [
 ('실차 전체', 'NOT_VERIFIED', 'LIMO가 없다. 접속·배포·센서·실제 링크·물리적 모터 격리를 확인하지 않았다.'),
 ('H6(STM32 정지·E-Stop)', 'NOT_VERIFIED', '모터 구동은 BLOCKED.'),
 ('G3·G4·V3e 통합 Gazebo', 'NOT_RUN', 'Smoke FAIL로 시작 조건을 충족하지 못했다.'),
 ('D2 원인과 수정', 'UNKNOWN', '여러 프로세스에서 발생한다는 R9x2 보고가 있다. 검증된 수정은 없다.'),
 ('F1·ACL 백포트, Vulcanexus 비교', 'NOT_RUN', '다운로드·빌드 승인은 사용자가 Claude-06에게 직접 전달할 예정이다. 이 색인을 만들 때 확인한 결과는 없다.'),
 ('분산 경로에서 UNVERIFIED 지도 주행 차단', 'OPEN', '차단 코드를 찾지 못했다(일부 파일의 정적 검색). 결함인지 아닌지는 Claude-04가 확인하고 있다. "차단됨"이라고 쓰지 않는다.'),
 ('체크포인트 복구(restore1)', 'NOT_RUN', '필수 런타임 시험을 실행하지 않았다. Anchor가 없는 기존 저장본으로는 복구할 수 없다.'),
 ('48 MB를 넘는 체크포인트 등록', 'OPEN', 'Claude-04·05의 공동 과제다.'),
 ('차동 모델 A/B(O6 등)', 'NOT_RUN', '계획과 판정 기준을 준비하고 있다. 이 색인을 만들 때 확인한 결과는 없다.'),
 ('계단·난간 인식', 'NOT_VERIFIED', '과거 시뮬레이션에서 계단과 난간 식별은 FAIL이었다. 기본값은 꺼짐이다.'),
 ('eBPF 네트워크 관측', 'NOT_IMPLEMENTED', '붙일 위치와 조건만 정리했다.'),
]


def evaluate(items=ITEMS, exp=EXP):
    out = []
    for ident, *_, sources, corrections in items:
        problems, refs = [], {}
        for rel, rx in sources + corrections:
            p = Path(exp) / rel
            if not p.is_file() or p.stat().st_size == 0:
                problems.append('MISSING_OR_EMPTY ' + rel)
                continue
            refs[rel] = hashlib.sha256(p.read_bytes()).hexdigest()
            if not re.search(rx, p.read_text(errors='replace')):
                problems.append('NOT_FOUND %s /%s/' % (rel, rx))
        out.append((ident, problems, refs))
    return out


def render(results):
    by = {r[0]: r for r in results}
    L = ['# 보고서용 검증 근거 색인 (2026-11-30, Claude-03이 원본 로그에서 생성)', '',
         '**H6 NOT_VERIFIED · Smoke FAIL · 실차 모터 구동 BLOCKED.** 아래에 실차 결과는 없다. 상태는 정정까지 반영한 값이므로 원본의 PASS 문구보다 우선한다.',
         'SUPPORTED는 "쓸 수 있는 표현"이 적힌 조건과 한계 안에서 원본과 맞는다는 뜻이다. 제품 전체나 실차에서의 성공이 아니다. 보고서에는 한계도 함께 쓴다.',
         '경로는 `experiments/` 기준이다. SHA-256은 앞 16자리이며 이 문서를 만든 시점의 값이다. 이후 결과가 바뀌면 새 파일로 다시 만든다.', '', '## 1. 원본과 대조한 근거', '',
         '| 번호 | 주제 | 상태 | 검증 수준 | 쓸 수 있는 표현 | 한계 |', '|---|---|---|---|---|---|']
    for ident, topic, state, level, text, limit, *_ in ITEMS:
        L.append('| %s | %s | **%s** | %s | %s | %s |' % (ident, topic, 'SOURCE_MISMATCH' if by[ident][1] else state, level, text, limit))
    L += ['', '## 2. 완료했다고 쓰면 안 되는 항목', '', '| 항목 | 상태 | 내용 |', '|---|---|---|'] + ['| %s | **%s** | %s |' % o for o in OPEN]
    L += ['', '## 3. 원본 파일', '', '| 번호 | 원본·정정 기록 | SHA-256 앞 16자리 |', '|---|---|---|']
    L += ['| %s | `%s` | `%s` |' % (i, rel, d[:16]) for i, _, refs in results for rel, d in refs.items()]
    return '\n'.join(L) + '\n'


def main(argv):
    res = evaluate()
    bad = [(i, p) for i, p, _ in res if p]
    for i, p in bad:
        print('SOURCE_MISMATCH', i, p)
    with os.fdopen(os.open(argv[0], os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644), 'w') as f:
        f.write(render(res))
    print('RESULT', 'EVIDENCE_SOURCES_MATCH' if not bad else 'EVIDENCE_SOURCE_MISMATCH', 'items=%d mismatched=%d open=%d' % (len(res), len(bad), len(OPEN)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
