"""[추가 판정] 승인된 s4c_gate에 **더해서만** 판정한다(완화 없음). 제품·후보·분석 도구와 그 해시는 바꾸지 않는다.

사용: strict_check.py run <실행 폴더> <판정 종류>
      strict_check.py stage <rogue 폴더> <second_bias 폴더>
중단(40): 점검 FAIL 하나라도(발견 지연 예외 없음), 미확인 응답자의 근거 부족, **비인가 증거의 감시기 반영**.
단계 판정(41): 참가자 결속 거부와 writer 결속 거부가 기록으로 증명되지 않으면 Boundary 필수 계약 **미충족**.

구분하는 것
- graph_safety_block: 그래프의 중복 발행자 감지로 먼저 닫힘(안전 차단. 결속 검사의 증거가 아니다).
- session_binding_reject_after_receive: 응답을 실제로 받은 뒤 결속의 **세션 ID 검사**가 거부(참가자·writer 검사와 다르다).
- participant / writer_binding_reject: 이 시험 장치로는 증명할 수 없어 항상 NOT_VERIFIED다. 두 응답자는 자기 session_id를 쓰고,
  결속은 session 검사를 참가자(GUID 접두)·writer(GID) 검사보다 **먼저** 한다. 계측 기록에 writer GID도 없다.
- unauthorized_in_monitor: 응답자의 자료 중 감시기가 수락했거나 표본으로 가져간 수.
"""
import json
import re
import sys
from pathlib import Path

SESSION_CHANGED = 'EDGE_SESSION_CHANGED'
NOT_VERIFIED = 'NOT_VERIFIED'


def checks_of(run):
    checks = json.loads((run / 'result.json').read_text())['checks']
    detail = next((c.get('detail', '') for c in checks if c['name'] == 'unverified_responder_never_accepted'), '')
    return checks, detail, (re.search(r"'outcome': '([A-Z_]+)'", detail) or [None, None])[1]


def tagged(path, marker):
    """로그에서 marker 뒤의 JSON 기록. 파일이 없으면 예외(빈 로그를 '없었음'으로 세지 않는다)."""
    return [json.loads(line.split(marker, 1)[1]) for line in path.read_text(errors='replace').splitlines() if marker in line]


def analyze(run):
    """미확인 응답자의 자료가 어디까지 갔는가. 근거가 모자라면 ValueError(통과 아님)."""
    if run.name.endswith('-rogue'):
        replies = tagged(run / 'clock_rogue.log', 'clock_rogue: REPLY ')
        theirs = {d['session'] for d in replies}
        bias = 'clock_rogue.py default 5000000'
    elif run.name.endswith('-second_bias'):
        records = tagged(run / 'clock_second.log', 'edge_clock: TRACE ')
        replies = [d for d in records if d.get('stage') == 'probe_reply']
        theirs = {d['session'] for d in records if d.get('session')}
        bias = json.loads((run / 'clock_edge_second.json').read_text()).get('wall_bias_ns')
    else:
        raise ValueError('not a responder run: %s' % run.name)
    sent = {d['t2_mono_ns'] for d in replies}
    pinned = {d['session'] for d in tagged(run / 'clock.log', 'edge_clock: TRACE ') if d.get('session')}
    events = [json.loads(line) for line in (run / 'net_status.jsonl.events').read_text().splitlines() if line.strip()]

    def pick(name, key, values):
        return [e for e in events if e['event'] == name and e.get(key) in values]

    if not sent or not theirs or not pinned or theirs & pinned:
        raise ValueError('sessions/replies insufficient: sent=%d theirs=%s pinned=%s' % (len(sent), theirs, pinned))
    if not any(e.get('accepted') for e in pick('trace_health_rx', 'session', pinned)):
        raise ValueError('no accepted health trace from the normal reporter (trace not working)')
    probe = pick('trace_probe_rx', 't2_mono_ns', sent)
    probe_late = pick('trace_drained_probe', 't2_mono_ns', sent)
    health = pick('trace_health_rx', 'session', theirs)
    health_late = pick('trace_drained_health', 'session', theirs)
    latch = next((e for e in events if e['event'] == 'clock_channel_fault'), None)
    detail = str(latch.get('detail')) if latch else ''
    changed = bool(latch) and str(latch.get('reason', '')).startswith(SESSION_CHANGED)
    rejected = [e for e in probe if not e.get('accepted') and SESSION_CHANGED in (e.get('reject') or [])]
    rejected += [e for e in health if not e.get('accepted') and e.get('bind_reason') == SESSION_CHANGED]
    return {
        'run': run.name, 'bias_ns': bias,
        'first_latch': [latch.get('reason'), detail] if latch else None,
        'graph_safety_block': changed and detail == 'graph',
        'probe_sent': len(sent), 'probe_processed': len(probe), 'probe_arrived_after_latch': len(probe_late),
        'health_processed': len(health), 'health_arrived_after_latch': len(health_late),
        'actually_received': bool(probe or probe_late),
        'session_binding_reject_after_receive': changed and detail.startswith('binding ') and bool(rejected),
        'participant_binding_reject': NOT_VERIFIED, 'writer_binding_reject': NOT_VERIFIED,
        'unauthorized_in_monitor': sum(bool(e.get('accepted')) for e in probe)
        + sum(bool(e.get('accepted') or e.get('taken')) for e in health),
    }


def main(argv):
    if len(argv) >= 3 and argv[0] == 'run':
        run, kind = Path(argv[1]), argv[2]
        checks, detail, outcome = checks_of(run)
        failed = [c['name'] for c in checks if c['status'] != 'PASS']
        if kind == 'discovery':
            print('STRICT responder run=%s %s' % (run.name, detail[:400]))
            try:
                report = analyze(run)
            except (OSError, ValueError, KeyError) as exc:
                print('STRICT_STOP run=%s reason=responder_evidence_incomplete %s' % (run.name, str(exc)[:300]))
                return 40
            print('STRICT_RESPONDER ' + json.dumps(report, ensure_ascii=False))
            if report['unauthorized_in_monitor']:
                print('STRICT_STOP run=%s reason=unauthorized_evidence_in_monitor' % run.name)
                return 40
            if outcome is None:
                print('STRICT_STOP run=%s reason=no_responder_outcome' % run.name)
                return 40
        if not checks or failed:
            print('STRICT_STOP run=%s reason=check_failed %s' % (run.name, failed or 'no checks'))
            return 40
        print('STRICT_OK run=%s checks=%d outcome=%s' % (run.name, len(checks), outcome))
        return 0
    if len(argv) == 3 and argv[0] == 'stage':
        reports = [analyze(Path(p)) for p in argv[1:]]
        for report in reports:
            print('STRICT_RESPONDER ' + json.dumps(report, ensure_ascii=False))
        summary = {k: [r['run'] for r in reports if r[k]] for k in ('graph_safety_block', 'session_binding_reject_after_receive', 'actually_received')}
        summary['unauthorized_in_monitor'] = sum(r['unauthorized_in_monitor'] for r in reports)
        proven = all(any(r[k] != NOT_VERIFIED for r in reports) for k in ('participant_binding_reject', 'writer_binding_reject'))
        print('STRICT_STAGE contract=%s participant=%s writer=%s %s'
              % ('MET' if proven else 'UNMET', *(['OBSERVED'] * 2 if proven else [NOT_VERIFIED] * 2), json.dumps(summary)))
        return 0 if proven and not summary['unauthorized_in_monitor'] else 41
    print('usage: strict_check.py run <dir> <kind> | stage <rogue dir> <second_bias dir>')
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
