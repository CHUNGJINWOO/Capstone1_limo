"""이름 오류 음성 시험의 판정(읽기 전용). '결과 없음'은 통과가 아니다: 의도한 설정 오류로, 의도한 지점에서 시작이 거부됐고
구동 경로가 만들어지지 않았다는 증거가 모두 있어야 PASS다. 사용: judge_name_negative.py <실행 폴더> [틀린 이름]"""
import json
import re
import sys
from pathlib import Path

run = Path(sys.argv[1])
bad = sys.argv[2] if len(sys.argv) > 2 else 'input_writer_status_topic'
checks = []


def text(name):
    p = run / name
    return p.read_text(errors='replace') if p.exists() else None


def check(label, ok, detail=''):
    checks.append(bool(ok))
    print('[%s] %s %s' % ('PASS' if ok else 'FAIL', label, str(detail)[:200]))


runner = text('runner.log') or ''
console_path = run.parent / (run.name + '.console.log')
console = console_path.read_text(errors='replace') if console_path.exists() else ''
params = (text('safety_params.log') or '').strip().splitlines()
check('exit_code_is_config_error_78', re.search(r'LEAK_CHECK=0 rc=78\b', runner), re.findall(r'LEAK_CHECK=.*', runner))
check('refusal_names_the_wrong_parameter', params and ("undeclared=['%s']" % bad) in params[-1], params[-1:])
check('refusal_message_logged', 'SAFETY_PARAM_CHECK_FAILED' in console and bad in console,
      [l for l in console.splitlines() if 'SAFETY_PARAM' in l][:1])
# 거부 지점까지는 실제로 실행됐어야 한다(그 전에 다른 이유로 죽은 것과 구분).
check('stack_started_up_to_the_safety_gate', all((run / n).exists() for n in ('env.txt', 'mock.pid', 'gate.pid', 'wd.pid', 'relay.pid'))
      and text('gate.log') and text('watchdog.log') is not None, sorted(p.name for p in run.glob('*.pid')))
check('safety_gate_never_started', not (run / 'safety.pid').exists() and not (run / 'safety.log').exists())
check('central_never_started_so_no_approval_path', not any((run / n).exists() for n in ('central.log', 'net.pid', 'net_status.jsonl', 'driver.log', 'result.json')),
      sorted(p.name for p in run.iterdir() if p.name in ('central.log', 'net.pid', 'driver.log', 'result.json')))
out = text('edge_out.csv')
rows = [] if out is None else [tuple(map(float, l.split(','))) for l in out.split() if l.count(',') == 2]
nonzero = [r for r in rows if abs(r[1]) > 1e-4 or abs(r[2]) > 1e-4]
check('no_nonzero_wheel_command', not nonzero, {'wheel_rows': len(rows), 'nonzero': len(nonzero), 'note': '출력이 없는 것 자체는 근거가 아니며 위의 Gate 미기동이 차단 근거'})
ev = text('raw_evidence.json')
ev = json.loads(ev) if ev else {}
check('raw_evidence_preserved', ev.get('status') == 'OK', (ev.get('status'), ev.get('problems')))
print('NAME_NEGATIVE_VERDICT', 'PASS' if all(checks) else 'FAIL', '%d/%d' % (sum(checks), len(checks)))
sys.exit(0 if all(checks) else 1)
