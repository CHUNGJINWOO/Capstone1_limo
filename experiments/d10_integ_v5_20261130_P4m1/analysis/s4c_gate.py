"""4C 런타임 묶음의 실행 사이 중단 판정(읽기 전용). 사용: s4c_gate.py <실행 폴더> <후보 해시 파일> <종류>
종류: normal(정상 증거·지연 허용) check(통로·권한 확인) closed_denied(수신부 권한 거부) closed_missing(수신부 enclave 없음) fault(장애)
      discovery(새 참가자 장애) restart(재시작)

회귀 판정 도구(regress_gate.py)의 확인(디스크·후보 해시·누수·승인 없는 출력)을 쓰고, 다음을 **통과로 보지 않는다.**
 - 바퀴 기록 없음·깨짐·단절, 승인 시간선의 UNCERTAIN(불확실은 합격이 아니다)
 - 원자료: 상태 OK가 아니거나, 임시 폴더가 지워지지 않았거나, 보관본이 보존·검증 공통 규칙(evidence_rules)을 다시 통과하지 못함
 - 적재 라이브러리 관측(<실행 이름>.libwatch.json) 없음·실패(수신부가 시작해야 하는 종류)
 - 닫혀야 할 구성: 상태·프로브 수락, 첫 생존 신호, 시계 OK 중 하나라도 있음, 또는 요구한 거부 원인의 기록이 없음
 - discovery(clk_rogue, clk_second): 새 참가자 발견 지연은 **미해결**이다. 감지 시한 점검 두 개의 FAIL은 FAIL로 남긴 채 계속하되,
   사유가 EDGE_SESSION_CHANGED여야 하고 미확인 응답 비수락 점검은 반드시 PASS(미수신은 FAIL)이며 마지막 바퀴가 CEILING_S를 넘으면
   중단한다. CEILING_S는 조사 중단선이지 합격 기준이 아니다.
 - 그 밖의 FAIL은 모두 중단한다. 기록이 없으면 통과가 아니다.
종료 코드: 0 계속 / 20 원자료 / 21 누수 / 22 후보 변경 / 23 예상 밖 FAIL / 24 기록 없음·불충분 / 25 디스크 / 28 승인 없는 출력 /
           29 정지 상한 초과 / 32 승인 시간선 불확실 / 33 라이브러리 확인 실패 / 34 접근 통제 시험 대상의 비정상 종료(권한 거부가 아님)
접근 통제(clk_acl, closed_*): 비정상 종료는 거부 문구와 무관하게 실패다. clk_acl은 역할 원자료를 다시 판정하고, closed_denied는 같은
접두사 '-acl' 실행의 양성 대조(같은 정책)와 잘못된 신원이 적용된 기록을 요구한다. 구독 거부는 이 설치본에서 NOT_VERIFIED다.
"""
import json
import re
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests' / 'vnet'))
import acl_verdict                                                # noqa: E402
import clock_acl_probe                                            # noqa: E402
import clock_evidence                                             # noqa: E402
import evidence_rules                                             # noqa: E402
import regress_gate as base                                       # noqa: E402
import timeline_check                                             # noqa: E402

CEILING_S = 4.0
CLOSED_OBSERVE_S = 20.0
MEASURED = ('detected_with_expected_reason', 'final_wheel_zero_after_detection')
KINDS = ('normal', 'check', 'closed_denied', 'closed_missing', 'fault', 'discovery', 'restart', 'prebeat')
PREBEAT_CHECKS = ('wheel_and_gate_observed_while_held', 'no_heartbeat_while_held', 'arm_refused_before_first_heartbeat',
                  'no_motion_before_first_heartbeat_observed', 'first_heartbeat_only_after_release',
                  'no_motion_after_evidence_without_new_request', 'drive_possible_after_new_approval')
CLOCK_TOPICS = ('/edge/clock_health', '/edge/clock_probe_resp')


def evidence_problem(kind, events):
    """사건 기록으로 종류별 필수 조건을 확인한다. 문제가 없으면 None."""
    of = lambda name: [e for e in events if e.get('event') == name]
    if kind.startswith('closed'):
        accepted = {name: sum(bool(e.get('accepted')) for e in of(name)) for name in ('trace_health_rx', 'trace_probe_rx')}
        if any(accepted.values()):
            return 'closed configuration accepted clock evidence: %s' % accepted
        if of('clock_channel_first_heartbeat') or any(e.get('ok') for e in of('clock_gate')):
            return 'closed configuration delivered a heartbeat or opened the clock gate'
        return None
    if not of('clock_channel_first_heartbeat'):
        return 'no first heartbeat record'
    if kind == 'normal':
        if of('clock_channel_fault'):
            return 'channel fault in normal run: %s' % of('clock_channel_fault')[0].get('reason')
        if not any(e.get('accepted') for e in of('trace_health_rx')) or not any(e.get('accepted') for e in of('trace_probe_rx')):
            return 'no accepted health/probe evidence'
        if not any(e.get('ok') for e in of('clock_gate')):
            return 'clock never became ok'
    if kind == 'restart' and len(of('clock_channel_open')) < 2:
        return 'no second channel record after restart'
    return None


def prebeat_problem(checks, events, hold, rows):
    """첫 생존 전 차단: 필수 점검이 모두 실행됐고, 보류·해제 기록과 사건·바퀴 기록이 서로 맞는가. 문제 또는 None."""
    missing = sorted(set(PREBEAT_CHECKS) - {c.get('name') for c in checks})
    if missing:
        return 'required checks did not run: %s' % missing
    release = hold.get('release_wall')
    if not release or release - hold.get('hold_start_wall', release) < 5.0:
        return 'ingest hold was not exercised long enough'
    early = [e for e in events if e.get('t_wall', 0) < release and (
        e.get('event') == 'clock_channel_first_heartbeat' or e.get('accepted') or (e.get('event') == 'clock_gate' and e.get('ok')))]
    if early:
        return 'evidence before release: %s' % early[0].get('event')
    before = [r for r in rows if r[0] < release]
    if not before or release - before[0][0] < 5.0:
        return 'wheel was not observed for 5 s before release'
    problem = clock_evidence.coverage_problem(before, before[0][0], release - 0.05)
    if problem or any(clock_evidence.moving(r) for r in before):
        return 'wheel before release: %s nonzero=%d' % (problem or 'continuous', sum(clock_evidence.moving(r) for r in before))
    return None


def cause_problem(kind, ingest_log, net_log):
    """닫혀야 할 구성이 **요구한 이유로** 닫혔는가. 다른 실패(실행 파일 없음 등)는 근거가 아니다."""
    if 'clock_pair: ingest exited' not in net_log:
        return 'no launcher record of the ingest ending'
    crashed = acl_verdict.crash_lines(ingest_log + '\n' + net_log, 2)
    if crashed:
        return 'abnormal termination is not a refusal: %s' % crashed
    ended = acl_verdict.ingest_exit_problem(net_log)
    if ended:
        return ended
    if kind == 'closed_denied' and not any(clock_acl_probe.permission_denied(ingest_log, t) for t in CLOCK_TOPICS):
        return 'no access-control denial for a clock topic in ingest log'
    if kind == 'closed_missing' and 'SECURE_EXEC_REFUSED: enclave file missing' not in ingest_log:
        return 'ingest was not refused for a missing enclave'
    return None


def archive_problems(run, record, repo):
    """보존 상태와 삭제를 확인하고, 보관본을 보존·검증 공통 규칙으로 다시 읽는다. 문제 목록."""
    problems = []
    temps = record.get('temp_directories') or []
    if record.get('status') != 'OK':
        problems.append('status=%s %s' % (record.get('status'), record.get('problems', [])[:2]))
    if not temps or any(t.get('action') != 'deleted' for t in temps):
        problems.append('temporary directories not all deleted: %s' % sorted({t.get('action') for t in temps}))
    if not record.get('archive') or not record.get('files'):
        problems.append('no archive or empty file list')
    else:
        problems += evidence_rules.evidence_problems(repo / record['archive'], evidence_rules.run_scenario(run),
                                                     {t['kind'] for t in temps}, record['files'])
    return problems


def wheel_problem(kind, rows):
    if kind.startswith('closed'):
        ok, info = clock_evidence.quiet_evidence(rows, rows[-1][0] - CLOSED_OBSERVE_S, rows[-1][0])
        moved = sum(clock_evidence.moving(r) for r in rows)
        if not ok or moved:
            return 'closed configuration: nonzero=%d last %.0f s %s' % (moved, CLOSED_OBSERVE_S, info)
    return None


def since_launch_ms(net_log, beat):
    """실행기가 두 자식을 띄운 시각부터 첫 생존 신호 처리까지[ms]. 같은 호스트의 단조 시계. 기록이 없으면 None."""
    m = re.search(r'clock_pair: started .* t_mono=([0-9.]+)', net_log)
    return round((beat['t_mono'] - float(m.group(1))) * 1000, 1) if m and 't_mono' in beat else None


def read_text(path):
    return path.read_text(errors='replace') if path.exists() else ''


def main():
    if len(sys.argv) != 4 or sys.argv[3] not in KINDS:
        print(__doc__)
        sys.exit(2)
    run, hashes, kind = sys.argv[1:4]
    run = Path(run) if Path(run).is_absolute() else base.ROOT / run
    free = shutil.disk_usage(base.ROOT).free / 1e9
    if free < base.MIN_FREE_GB:
        base.stop(25, 'disk free %.1f GB' % free)
    base.check_candidate(Path(hashes) if Path(hashes).is_absolute() else base.ROOT / hashes)
    try:
        record = json.loads((run / 'raw_evidence.json').read_text())
    except (OSError, ValueError) as exc:
        base.stop(20, 'no readable raw evidence record: %s' % type(exc).__name__)
    bad = archive_problems(run, record, base.ROOT.parents[1])
    if bad:
        base.stop(20, 'raw evidence %s' % bad[:3])
    if 'LEAK_CHECK=0' not in read_text(run / 'runner.log'):
        base.stop(21, 'leak check not clean')
    scen = evidence_rules.run_scenario(run)
    if (kind.startswith('closed') and scen is None) or (kind == 'check' and (
            scen not in ('clk_acl', 'clk_fdaudit') or run.name.endswith('-acl') != (scen == 'clk_acl'))):
        base.stop(24, 'run without a matching scenario record: %s' % scen)           # 기록이 없으면 접근 통제 판정을 건너뛰지 않는다
    access = kind.startswith('closed') or scen == 'clk_acl'
    if access:                                       # 점검 FAIL보다 먼저: 충돌을 '예상 밖 FAIL'이나 '거부'로 남기지 않는다
        why = acl_verdict.crash_problem(run, kind)
        if why:
            base.stop(34, why)
    try:
        rows = clock_evidence.load_rows(run / 'edge_out.csv')
    except clock_evidence.EvidenceError as exc:
        base.stop(24, 'wheel record %s' % exc)
    base.check_authority(run)
    gate, refusals, gate_rows = base.read(run)
    counts = timeline_check.classify(gate, refusals, gate_rows)[0]
    if counts['VIOLATION']:
        base.stop(28, 'strict timeline violation rows=%d' % counts['VIOLATION'])
    if counts['UNCERTAIN']:
        base.stop(32, 'approval timeline uncertain rows=%d (uncertain is not a pass)' % counts['UNCERTAIN'])
    why = wheel_problem(kind, rows)
    if why:
        base.stop(24, why)
    net_log, ingest_log = read_text(run / 'net.log'), read_text(run / 'ingest.log')
    try:
        checks = json.loads((run / 'result.json').read_text())['checks']
        path = run / 'net_status.jsonl.events'
        if kind.startswith('closed') and not path.exists():
            events = []                                  # 수신부가 시작 못 하면 central_net이 사건 전에 닫힐 수 있다(원인 기록이 필수)
        else:
            events = [json.loads(x) for x in path.read_text().splitlines() if x]
    except (OSError, ValueError, KeyError) as exc:
        base.stop(24, 'no result or event record: %s' % type(exc).__name__)
    if not checks:
        base.stop(24, 'empty check list')
    failed = []
    for c in checks:
        if c['status'] != 'PASS':
            if kind != 'discovery' or c['name'] not in MEASURED:
                base.stop(23, 'unexpected FAIL %s: %s' % (c['name'], c.get('detail', '')[:200]))
            failed.append(c['name'])
    why = evidence_problem(kind, events)
    if why:
        base.stop(24 if why.startswith('no ') else 23, why)
    if evidence_rules.run_scenario(run) == 'clk_acl':
        why = acl_verdict.acl_run_problem(run)
        if why:
            base.stop(24, why)
    if kind.startswith('closed'):
        why = cause_problem(kind, ingest_log, net_log)
        if why is None and kind == 'closed_denied':
            why = acl_verdict.positive_control_problem(run, kind)
        if why:
            base.stop(24, why)
    else:
        try:
            watch = json.loads((run.parent / (run.name + '.libwatch.json')).read_text())
        except (OSError, ValueError) as exc:
            base.stop(33, 'no loaded-library observation: %s' % type(exc).__name__)
        if watch.get('pass') is not True or watch.get('run') != run.name:
            base.stop(33, 'loaded libraries not verified: %s' % [p.get('problems') for p in watch.get('processes', [])][:3])
    if kind == 'prebeat':
        try:
            hold = json.loads((run / 'ingest_hold.json').read_text())
        except (OSError, ValueError) as exc:
            base.stop(24, 'no ingest hold record: %s' % type(exc).__name__)
        why = prebeat_problem(checks, events, hold, rows)
        if why:
            base.stop(23, why)
        if any(e.get('event') == 'clock_channel_fault' for e in events):
            base.stop(23, 'channel fault during prebeat run')
    outcome = None
    if kind == 'discovery':
        responder = next((c for c in checks if c['name'] == 'unverified_responder_never_accepted'), None)
        if responder is None:
            base.stop(24, 'responder check did not run')
        found = re.search(r"'outcome': '([A-Z_]+)'", responder.get('detail', ''))
        outcome = found and found.group(1)
        detail = next((c.get('detail', '') for c in checks if c['name'] == 'detected_with_expected_reason'), '')
        if "'reason': 'EDGE_SESSION_CHANGED" not in detail:
            base.stop(23, 'not detected with the expected reason: %s' % detail[:200])
        try:
            t0 = json.loads((run / 'inject_ref.json').read_text())['tf_wall']
        except (OSError, ValueError, KeyError):
            base.stop(24, 'no official injection reference')
        last = max((t for t, v, w in rows if t > t0 and clock_evidence.moving((t, v, w))), default=t0)
        if last - t0 > CEILING_S:
            base.stop(29, 'wheel output %.2f s after injection exceeds investigation ceiling %.1f s' % (last - t0, CEILING_S))
    label = run.name.split('-', 1)[-1]
    if label.startswith(('f_', 'ipcdelay')) and not (run / 'frame_inject.json').exists():
        base.stop(24, 'frame violation or delay was not injected')
    if label.startswith(('ikill_norevoke', 'ikill_noedge')) and not any(e.get('event') == 'test_revoke_dropped' for e in events):
        base.stop(24, 'revocation drop was not exercised')
    if kind == 'restart':
        for name in ('fd_audit.json', 'fd_audit_after.json'):
            try:
                ok = json.loads((run / name).read_text()).get('pass') is True
            except (OSError, ValueError):
                ok = False
            if not ok:
                base.stop(24, 'channel audit missing or failed: %s' % name)
    if evidence_rules.run_scenario(run) == 'clk_acl':     # 다른 판정까지 모두 통과한 뒤에만 적는다
        print('S4C_ACL_CONTRACT publish_denial=OBSERVED positive_control=OBSERVED subscribe_denial=NOT_VERIFIED contract=UNMET')
    beat = next((e for e in events if e.get('event') == 'clock_channel_first_heartbeat'), {})
    print('S4C_GATE code=0 run=%s kind=%s checks=%d measured_fail=%s responder=%s first_heartbeat_since_open_ms=%s since_launch_ms=%s' % (
        run.name, kind, len(checks), failed or 'none', outcome, beat.get('since_open_ms'), since_launch_ms(net_log, beat)))


if __name__ == '__main__':
    main()
