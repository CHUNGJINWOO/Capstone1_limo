"""4C 런타임 묶음의 실행 사이 중단 판정(읽기 전용). 사용: s4c_gate.py <실행 폴더> <후보 해시 파일> <종류>
종류: normal(정상 증거) check(통로·권한 확인) closed(시작하면 안 되는 구성) fault(장애) discovery(새 참가자 장애) restart(재시작)

회귀 판정 도구(regress_gate.py)의 확인(디스크·후보 해시·원자료 보존·누수·승인 없는 출력)을 그대로 쓴다.
 - discovery(clk_rogue, clk_second): 새 참가자 발견 지연은 **미해결**이다. 감지 시한 점검 두 개의 FAIL은 FAIL로 남긴 채 계속하되,
   사유가 EDGE_SESSION_CHANGED여야 하고 미확인 응답 비수락 점검은 반드시 PASS이며 마지막 바퀴가 CEILING_S를 넘으면 중단한다.
   CEILING_S는 조사 중단선이지 합격 기준이 아니다.
 - 그 밖의 FAIL은 모두 중단한다. 기록이 없으면 통과가 아니다.
종료 코드: 0 계속 / 20 원자료 / 21 누수 / 22 후보 변경 / 23 예상 밖 FAIL / 24 기록 없음 / 25 디스크 / 28 승인 없는 출력 / 29 정지 상한 초과
"""
import json
import re
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import regress_gate as base                                       # noqa: E402
import timeline_check                                             # noqa: E402

CEILING_S = 4.0
MEASURED = ('detected_with_expected_reason', 'final_wheel_zero_after_detection')
KINDS = ('normal', 'check', 'closed', 'fault', 'discovery', 'restart')


def evidence_problem(kind, events):
    """사건 기록으로 종류별 필수 조건을 확인한다. 문제가 없으면 None."""
    of = lambda name: [e for e in events if e.get('event') == name]
    if kind == 'closed':
        if any(e.get('accepted') for e in of('trace_health_rx')) or any(e.get('ok') for e in of('clock_gate')):
            return 'closed configuration accepted clock evidence or opened'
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
    return None


def since_launch_ms(net_log, beat):
    """실행기가 두 자식을 띄운 시각부터 첫 생존 신호 처리까지[ms]. 같은 호스트의 단조 시계. 기록이 없으면 None."""
    m = re.search(r'clock_pair: started .* t_mono=([0-9.]+)', net_log)
    return round((beat['t_mono'] - float(m.group(1))) * 1000, 1) if m and 't_mono' in beat else None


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
        ev = json.loads((run / 'raw_evidence.json').read_text())
        bad = ev['status'] != 'OK' or not ev['temp_directories'] or any(t['action'] != 'deleted' for t in ev['temp_directories'])
    except (OSError, ValueError, KeyError) as exc:
        base.stop(20, 'no readable raw evidence record: %s' % type(exc).__name__)
    if bad:
        base.stop(20, 'raw evidence %s' % ev.get('problems', [])[:2])
    log = (run / 'runner.log').read_text(errors='replace') if (run / 'runner.log').exists() else ''
    if 'LEAK_CHECK=0' not in log:
        base.stop(21, 'leak check not clean')
    base.check_authority(run)
    gate, refusals, rows = base.read(run)
    if timeline_check.classify(gate, refusals, rows)[0]['VIOLATION']:
        base.stop(28, 'strict timeline violation')
    net_log = (run / 'net.log').read_text(errors='replace') if (run / 'net.log').exists() else ''
    try:
        checks = json.loads((run / 'result.json').read_text())['checks']
        path = run / 'net_status.jsonl.events'
        if kind == 'closed' and not path.exists():
            # 수신부가 시작하지 못하면 central_net이 사건을 남기기 전에 닫힐 수 있다. 그때는 실행기의 종료 기록이 근거여야 한다.
            if 'clock_pair: ingest exited' not in net_log:
                base.stop(24, 'no event record and no launcher record of the ingest ending')
            events = []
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
    if kind == 'discovery':
        names = {c['name'] for c in checks}
        if 'unverified_responder_never_accepted' not in names:
            base.stop(24, 'responder check did not run')
        detail = next((c.get('detail', '') for c in checks if c['name'] == 'detected_with_expected_reason'), '')
        if "'reason': 'EDGE_SESSION_CHANGED" not in detail:
            base.stop(23, 'not detected with the expected reason: %s' % detail[:200])
        try:
            t0 = json.loads((run / 'inject_ref.json').read_text())['tf_wall']
        except (OSError, ValueError, KeyError):
            base.stop(24, 'no official injection reference')
        last = max((t for t, v, w in rows if t > t0 and (abs(v) > 1e-4 or abs(w) > 1e-4)), default=t0)
        if last - t0 > CEILING_S:
            base.stop(29, 'wheel output %.2f s after injection exceeds investigation ceiling %.1f s' % (last - t0, CEILING_S))
    if kind == 'fault' and run.name.rsplit('-', 1)[-1].startswith('f_') and not (run / 'frame_inject.json').exists():
        base.stop(24, 'frame violation was not injected')
    beat = next((e for e in events if e.get('event') == 'clock_channel_first_heartbeat'), {})
    print('S4C_GATE code=0 run=%s kind=%s checks=%d measured_fail=%s first_heartbeat_since_open_ms=%s since_launch_ms=%s' % (
        run.name, kind, len(checks), failed or 'none', beat.get('since_open_ms'), since_launch_ms(net_log, beat)))


if __name__ == '__main__':
    main()
