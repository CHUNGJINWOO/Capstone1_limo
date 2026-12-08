#!/usr/bin/env python3
"""I-1 실행 1회의 판정 요약. 사용: i1_report.py <run 폴더> <실행기 종료 코드>
종료 0 = 모든 점검 PASS, 잔류 프로세스 없음, 원자료 보존 성공, 실행기 종료 0. 그 밖은 1(다음 시험을 시작하지 않는다)."""
import json
import sys
from pathlib import Path

run, rc = Path(sys.argv[1]), int(sys.argv[2])
console = run.parent / (run.name + '.console.log')
text = console.read_text(errors='replace') if console.is_file() else ''
problems = []
try:
    result = json.loads((run / 'result.json').read_text())
except (OSError, ValueError) as exc:
    result = None
    problems.append(f'result.json 없음: {exc}')
if result is not None:
    print(run.name, result['scenario'], result['summary'])
    for check in result['checks']:
        if check['status'] != 'PASS':
            print('  FAIL', check['name'], check['detail'][:400])
    if not result['checks'] or result['summary'].get('FAIL'):
        problems.append('점검 FAIL 또는 점검 0개')
if (run / 'i1_notes.json').is_file():
    print('  관찰(판정 아님):', (run / 'i1_notes.json').read_text()[:1500])
for need in ('LEAK_CHECK=0', 'RAW_PRESERVE=OK'):
    if need not in text:
        problems.append(need + ' 없음')
if rc != 0:
    problems.append(f'실행기 종료 코드 {rc}')
print('판정:', '통과' if not problems else '중단 — ' + '; '.join(problems))
sys.exit(0 if not problems else 1)
