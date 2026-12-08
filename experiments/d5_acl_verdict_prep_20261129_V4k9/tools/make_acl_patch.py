"""ACL 판정 수정안의 diff를 만든다(기준 폴더는 읽기만). 사용: make_acl_patch.py <기준 폴더> <새 패치 파일>

새 파일 2개와 시험 1개, 통째로 바꾸는 확인 도구 1개는 이 폴더의 files/에서, 나머지는 기준 파일의 **정해진 구간만** 바꿔서 만든다.
각 구간은 기준에 정확히 한 번 있어야 하고, 확인 도구는 기준 해시가 같아야 한다. 다르면 아무것도 만들지 않는다.
"""
import difflib
import hashlib
import sys
from pathlib import Path

PROBE_BASE_SHA = 'b69a64e3a39d4b20'          # f8·U5r8(16:41)의 tests/vnet/clock_acl_probe.py
HERE = Path(__file__).resolve().parent.parent

SCENARIO = [(
    """    d.spin(3.0)
    if what == 'acl':                       # 허용된 역할(수신부·보고기)이 실제로 받고 있는가: 검사 전의 수락 기록
        seen = events(out)
        got_health = any(e['event'] == 'trace_health_rx' and e.get('accepted') for e in seen)
        got_probe = any(e['event'] == 'trace_probe_rx' and e.get('accepted') for e in seen)
        d.check('allowed_roles_deliver_evidence', got_health and got_probe, {'health': got_health, 'probe': got_probe})
""",
    """    d.spin(3.0)
    if what == 'acl':                       # 허용된 역할(수신부·보고기)이 실제로 받고 있는가: 검사 전의 수락 기록(양성 대조)
        def delivered():
            seen = events(out)
            return (any(e['event'] == 'trace_health_rx' and e.get('accepted') for e in seen),
                    any(e['event'] == 'trace_probe_rx' and e.get('accepted') for e in seen))
        began = time.time()
        d.until(lambda: all(delivered()), ACL_EVIDENCE_WAIT_S)     # 양성 대조를 기다리는 상한. 감지·정지 시한이 아니다
        got_health, got_probe = delivered()
        d.check('allowed_roles_deliver_evidence', got_health and got_probe,
                {'health': got_health, 'probe': got_probe, 'waited_s': round(time.time() - began, 1)})
"""), (
    """def run_inspection(d, out, what):
""",
    """ACL_EVIDENCE_WAIT_S = 60.0


def run_inspection(d, out, what):
""")]

RUNNER = [(
    """timeout 30 python3 -s -u "$HERE/clock_acl_probe.py" $r "$OUT/acl_$r.json" >> "$OUT/acl_probe.log" 2>&1 &""",
    """python3 -s -u "$HERE/acl_supervise.py" $r "$OUT/acl_$r.json" -- python3 -s -u "$HERE/clock_acl_probe.py" $r "$OUT/acl_$r.json" >> "$OUT/acl_probe.log" 2>&1 &""")]

GATE = [
    ("""import clock_acl_probe                                            # noqa: E402
""", """import acl_verdict                                                # noqa: E402
import clock_acl_probe                                            # noqa: E402
"""),
    ("""종료 코드: 0 계속 / 20 원자료 / 21 누수 / 22 후보 변경 / 23 예상 밖 FAIL / 24 기록 없음·불충분 / 25 디스크 / 28 승인 없는 출력 /
           29 정지 상한 초과 / 32 승인 시간선 불확실 / 33 라이브러리 확인 실패
""", """종료 코드: 0 계속 / 20 원자료 / 21 누수 / 22 후보 변경 / 23 예상 밖 FAIL / 24 기록 없음·불충분 / 25 디스크 / 28 승인 없는 출력 /
           29 정지 상한 초과 / 32 승인 시간선 불확실 / 33 라이브러리 확인 실패 / 34 접근 통제 시험 대상의 비정상 종료(권한 거부가 아님)
접근 통제(clk_acl, closed_*): 비정상 종료는 거부 문구와 무관하게 실패다. clk_acl은 역할 원자료를 다시 판정하고, closed_denied는 같은
접두사 '-acl' 실행의 양성 대조(같은 정책)와 잘못된 신원이 적용된 기록을 요구한다. 구독 거부는 이 설치본에서 NOT_VERIFIED다.
"""),
    ("""    if 'clock_pair: ingest exited' not in net_log:
        return 'no launcher record of the ingest ending'
""", """    if 'clock_pair: ingest exited' not in net_log:
        return 'no launcher record of the ingest ending'
    crashed = acl_verdict.crash_lines(ingest_log + '\\n' + net_log, 2)
    if crashed:
        return 'abnormal termination is not a refusal: %s' % crashed
    ended = acl_verdict.ingest_exit_problem(net_log)
    if ended:
        return ended
"""),
    ("""    if 'LEAK_CHECK=0' not in read_text(run / 'runner.log'):
        base.stop(21, 'leak check not clean')
""", """    if 'LEAK_CHECK=0' not in read_text(run / 'runner.log'):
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
"""),
    ("""    if kind.startswith('closed'):
        why = cause_problem(kind, ingest_log, net_log)
        if why:
            base.stop(24, why)
""", """    if evidence_rules.run_scenario(run) == 'clk_acl':
        why = acl_verdict.acl_run_problem(run)
        if why:
            base.stop(24, why)
    if kind.startswith('closed'):
        why = cause_problem(kind, ingest_log, net_log)
        if why is None and kind == 'closed_denied':
            why = acl_verdict.positive_control_problem(run, kind)
        if why:
            base.stop(24, why)
"""),
    ("""    beat = next((e for e in events if e.get('event') == 'clock_channel_first_heartbeat'), {})
""", """    if evidence_rules.run_scenario(run) == 'clk_acl':     # 다른 판정까지 모두 통과한 뒤에만 적는다
        print('S4C_ACL_CONTRACT publish_denial=OBSERVED positive_control=OBSERVED subscribe_denial=NOT_VERIFIED contract=UNMET')
    beat = next((e for e in events if e.get('event') == 'clock_channel_first_heartbeat'), {})
"""),
]

EVIDENCE_TEST = [(
    """        (run / 'net.log').write_text('clock_pair: ingest exited rc=2\\n')
        (run / 'ingest.log').write_text('rt/edge/clock_health topic not found in allow rule.\\n')
        (run / 'net_status.jsonl.events').write_text('')
        self.assertEqual(self.code(exp, run, 'closed_denied'), 0)
""", """        (run / 'net.log').write_text('clock_pair: ingest exited rc=2\\n')
        (run / 'ingest.log').write_text('rt/edge/clock_health topic not found in allow rule.\\n')
        (run / 'net_status.jsonl.events').write_text('')
        # 거부 문구만으로는 통과가 아니다(양성 대조·신원 기록 필요). 통과하는 구성은 test_acl_verdict.py가 본다.
        self.assertEqual(self.code(exp, run, 'closed_denied'), 24)
        (run / 'net.log').write_text('clock_pair: ingest exited rc=-11\\n')
        self.assertEqual(self.code(exp, run, 'closed_denied'), 34)
        (run / 'net.log').write_text('clock_pair: ingest exited rc=2\\n')
""")]

REPLACE = {'tests/vnet/clock_scenario.py': SCENARIO, 'tests/vnet/run_vnet.sh': RUNNER, 'analysis/s4c_gate.py': GATE,
           'tests/test_clock_evidence.py': EVIDENCE_TEST}
NEW = ('tests/vnet/acl_verdict.py', 'tests/vnet/acl_supervise.py', 'tests/test_acl_verdict.py')


def main(base, out):
    chunks = []
    for rel, pairs in REPLACE.items():
        old = (base / rel).read_text()
        new = old
        for a, b in pairs:
            assert new.count(a) == 1, (rel, new.count(a), a[:80])
            new = new.replace(a, b)
        chunks += difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/' + rel, 'b/' + rel)
    rel = 'tests/vnet/clock_acl_probe.py'
    assert hashlib.sha256((base / rel).read_bytes()).hexdigest().startswith(PROBE_BASE_SHA), 'probe base changed'
    chunks += difflib.unified_diff((base / rel).read_text().splitlines(True), (HERE / 'files' / rel).read_text().splitlines(True),
                                   'a/' + rel, 'b/' + rel)
    for rel in NEW:
        assert not (base / rel).exists(), ('already exists', rel)
        chunks += difflib.unified_diff([], (HERE / 'files' / rel).read_text().splitlines(True), '/dev/null', 'b/' + rel)
    with open(out, 'x') as f:
        f.write(''.join(chunks))
    print('ok')


if __name__ == '__main__':
    main(Path(sys.argv[1]), Path(sys.argv[2]))
