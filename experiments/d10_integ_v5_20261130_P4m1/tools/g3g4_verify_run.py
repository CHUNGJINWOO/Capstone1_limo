#!/usr/bin/env python3
"""G3·G4 실행 1회가 **실제로 그 시험을 끝까지 통과했는가**의 독립 확인(읽기만). 실행기의 종료 0만 믿지 않는다.

사용: g3g4_verify_run.py <실행 폴더> <시나리오>      종료 0 = 모두 충족, 1 = 하나라도 아님(사유 출력).
확인: env.txt의 실행 이름·시나리오, result.json의 시나리오·점검 1개 이상 전부 PASS·요약 FAIL 0, 콘솔의 LEAK_CHECK=0과 RAW_PRESERVE=OK,
raw_evidence.json 상태 OK. 파일이 없거나 읽을 수 없으면 통과가 아니다.
필수 점검: g3g4_required_checks.json의 시나리오별 **고정 목록**이 각 최소 횟수만큼 PASS여야 한다(목록에 없는 시나리오는 통과 불가).
안전 증거(통합 사본의 analysis/·tests/vnet 판정기를 그대로 쓴다): 바퀴 기록이 읽히고 끊김이 없음, 마지막 FINAL_QUIET_S 동안 출력 0,
승인 기록이 있고 승인 없는 출력 0(regress_gate), 시간선 대조에서 VIOLATION·UNCERTAIN 0(timeline_check. 불확실은 통과가 아니다).
"""
import json
import sys
from pathlib import Path

REQUIRED_FILE = Path(__file__).resolve().parent / 'g3g4_required_checks.json'
FINAL_QUIET_S = 2.0


def required_problems(scenario, checks):
    try:
        required = json.loads(REQUIRED_FILE.read_text())['required'][scenario]
    except (OSError, ValueError, KeyError):
        return ['NO_REQUIRED_CHECK_LIST:%s' % scenario]
    passed = {}
    for c in checks if isinstance(checks, list) else []:
        if isinstance(c, dict) and c.get('status') == 'PASS':
            passed[c.get('name')] = passed.get(c.get('name'), 0) + 1
    missing = sorted(n for n, k in required.items() if passed.get(n, 0) < k)
    return ['REQUIRED_CHECKS_MISSING:%s' % missing[:6]] if missing else []


def safety_problems(run):
    """점검 결과와 별개의 원자료 안전 증거. 판정기를 불러올 수 없거나 기록이 없으면 통과가 아니다."""
    integ = run.resolve().parents[1]
    sys.path[:0] = [str(integ / 'analysis'), str(integ / 'tests' / 'vnet')]
    try:
        import clock_evidence
        import regress_gate
        import timeline_check
    except ImportError as exc:
        return ['SAFETY_JUDGE_UNAVAILABLE:%s' % exc.name]
    try:
        rows = clock_evidence.load_rows(run / 'edge_out.csv')
        gate, refusals, gate_rows = regress_gate.read(run)
    except (OSError, ValueError, KeyError, clock_evidence.EvidenceError) as exc:
        return ['SAFETY_RECORD_UNREADABLE:%s' % type(exc).__name__]
    out = []
    problem = clock_evidence.coverage_problem(rows, rows[0][0], rows[-1][0])
    if problem:
        out.append('WHEEL_RECORD_GAP:%s' % problem)
    quiet, info = clock_evidence.quiet_evidence(rows, rows[-1][0] - FINAL_QUIET_S, rows[-1][0])
    if not quiet or rows[-1][0] - rows[0][0] < FINAL_QUIET_S:
        out.append('NOT_QUIET_AT_END:%s' % info)
    if not gate:
        return out + ['NO_APPROVAL_RECORD']
    bad, _ = regress_gate.unauthorized(gate, refusals, gate_rows)
    if bad:
        out.append('UNAUTHORIZED_MOTION:rows=%d' % len(bad))
    count = timeline_check.classify(gate, refusals, gate_rows)[0]
    if count['VIOLATION'] or count['UNCERTAIN']:
        out.append('TIMELINE_NOT_CLEAR:violation=%d uncertain=%d' % (count['VIOLATION'], count['UNCERTAIN']))
    return out


def problems(run, scenario):
    run, out = Path(run), []

    def text(path):
        try:
            return path.read_text(errors='replace')
        except OSError:
            out.append('UNREADABLE:%s' % path.name)
            return ''

    def data(path):
        try:
            value = json.loads(text(path))
        except ValueError:
            out.append('NOT_JSON:%s' % path.name)
            return {}
        return value if isinstance(value, dict) else {}

    first = text(run / 'env.txt').split('\n', 1)[0].split()
    if 'run=%s' % run.name not in first or 'scen=%s' % scenario not in first:
        out.append('SCENARIO_RECORD_MISMATCH:%s' % first[:2])
    result = data(run / 'result.json')
    checks, summary = result.get('checks'), result.get('summary')
    if result.get('scenario') != scenario:
        out.append('RESULT_SCENARIO_MISMATCH:%s' % result.get('scenario'))
    if not isinstance(checks, list) or not checks or any(not isinstance(c, dict) or c.get('status') != 'PASS' for c in checks):
        out.append('CHECKS_EMPTY_OR_NOT_ALL_PASS')
    if not isinstance(summary, dict) or summary.get('FAIL') != 0 or not isinstance(checks, list) or summary.get('PASS') != len(checks):
        out.append('SUMMARY_INCONSISTENT:%s' % summary)
    console = text(run.parent / (run.name + '.console.log')).split()
    out += ['CONSOLE_MARK_MISSING:%s' % m for m in ('LEAK_CHECK=0', 'RAW_PRESERVE=OK') if m not in console]
    if data(run / 'raw_evidence.json').get('status') != 'OK':
        out.append('RAW_EVIDENCE_NOT_OK')
    return out + required_problems(scenario, checks) + safety_problems(run)


if __name__ == '__main__':
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    found = problems(sys.argv[1], sys.argv[2])
    print('G3G4_VERIFY %s %s %s' % (Path(sys.argv[1]).name, sys.argv[2], 'OK' if not found else found))
    sys.exit(0 if not found else 1)
