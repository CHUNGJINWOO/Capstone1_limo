#!/usr/bin/env python3
"""G3·G4 실행 1회가 **실제로 그 시험을 끝까지 통과했는가**의 독립 확인(읽기만). 실행기의 종료 0만 믿지 않는다.

사용: g3g4_verify_run.py <실행 폴더> <시나리오>      종료 0 = 모두 충족, 1 = 하나라도 아님(사유 출력).
확인: env.txt의 실행 이름·시나리오, result.json의 시나리오·점검 1개 이상 전부 PASS·요약 FAIL 0, 콘솔의 LEAK_CHECK=0과 RAW_PRESERVE=OK,
raw_evidence.json 상태 OK. 파일이 없거나 읽을 수 없으면 통과가 아니다.
"""
import json
import sys
from pathlib import Path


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
    return out


if __name__ == '__main__':
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    found = problems(sys.argv[1], sys.argv[2])
    print('G3G4_VERIFY %s %s %s' % (Path(sys.argv[1]).name, sys.argv[2], 'OK' if not found else found))
    sys.exit(0 if not found else 1)
