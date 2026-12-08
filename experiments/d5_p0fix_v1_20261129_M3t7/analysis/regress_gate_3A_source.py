"""회귀의 실행 사이 중단 판정(읽기 전용). 사용: regress_gate.py <실행 폴더> <후보 해시 파일(후보 최상위 기준)>
종료 코드: 0 계속 / 20 원자료 보존 실패·미확인 / 21 잔류 프로세스 / 22 후보 파일 변경 / 23 예상 밖 FAIL(시험 불성립 포함)
           24 결과 없음 / 25 디스크 여유 부족
'기존에 알려진 FAIL'은 아래의 (시험, 점검) 쌍이 정해진 조건일 때뿐이다. 기록은 FAIL 그대로이며 PASS로 세지 않는다.
그 밖의 FAIL은 이름과 무관하게 중단한다(주행 전 비영 출력이 없는 불성립, 정지 시한 초과, 무재개 위반 포함)."""
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MIN_FREE_GB = 5
KNOWN = {
    # 시험 설계: Central이 먼저 RESTART_REQUIRED로 닫는다. 승인·이동이 없을 때만 알려진 FAIL이다.
    ('stop-gatenowatch', 'new_approval_rejected_for_expected_reason'): lambda d: "'armed': False" in d and 'SUCCEEDED' not in d,
    # 새 참가자 발견 지연(미해결). 감지는 됐고 사유가 맞을 때만. 정지 시한 항목이 함께 실패하면 중단된다.
    ('clk-second', 'detected_with_expected_reason'): lambda d: "'reason': 'EDGE_SESSION_CHANGED" in d,
    ('clk-sensordup', 'detected_with_expected_reason'): lambda d: "'reason': 'MULTIPLE_SENSOR_PUBLISHERS" in d,
}


def stop(code, why):
    print('REGRESS_GATE code=%d %s' % (code, why))
    sys.exit(code)


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    run = Path(sys.argv[1])
    run = run if run.is_absolute() else ROOT / run
    base = Path(sys.argv[2])
    base = base if base.is_absolute() else ROOT / base
    name = re.sub(r'-t\d+$', '', run.name).split('-', 1)[-1]
    free = shutil.disk_usage(ROOT).free / 1e9
    if free < MIN_FREE_GB:
        stop(25, 'disk free %.1f GB < %d' % (free, MIN_FREE_GB))
    h = subprocess.run(['sha256sum', '-c', '--quiet', str(base)], cwd=ROOT, capture_output=True, text=True)
    if h.returncode != 0:
        stop(22, 'candidate files changed or hash file unreadable: %s' % (h.stdout + h.stderr)[:200])
    try:
        ev = json.loads((run / 'raw_evidence.json').read_text())
        bad = ev['status'] != 'OK' or not ev['temp_directories'] or any(t['action'] != 'deleted' for t in ev['temp_directories'])
    except (OSError, ValueError, KeyError) as exc:
        stop(20, 'no readable raw evidence record: %s' % type(exc).__name__)
    if bad:
        stop(20, 'raw evidence %s %s temp=%s' % (ev['status'], ev.get('problems', [])[:2], sorted({t['action'] for t in ev['temp_directories']})))
    try:
        log = (run / 'runner.log').read_text(errors='replace')
    except OSError:
        log = ''
    if 'LEAK_CHECK=0' not in log:
        stop(21, 'leak check not clean')
    try:
        checks = json.loads((run / 'result.json').read_text())['checks']
    except (OSError, ValueError, KeyError):
        stop(24, 'no result.json (a missing result is never a pass)')
    if not checks:
        stop(24, 'empty check list')
    known = []
    for c in checks:
        if c['status'] == 'PASS':
            continue
        rule = KNOWN.get((name, c['name']))
        if rule is None or not rule(c.get('detail', '')):
            stop(23, 'unexpected FAIL %s: %s' % (c['name'], c.get('detail', '')[:200]))
        known.append(c['name'])
    print('REGRESS_GATE code=0 run=%s checks=%d known_fail=%s' % (run.name, len(checks), known or 'none'))


if __name__ == '__main__':
    main()
