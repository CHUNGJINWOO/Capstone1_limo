"""회귀의 실행 사이 중단 판정(읽기 전용). 사용: regress_gate.py <실행 폴더> <후보 해시 파일(후보 최상위 기준)>
                                        regress_gate.py --rules-only <실행 폴더>   (결과·알려진 FAIL 규칙만: 도구 확인용)
종료 코드: 0 계속 / 20 원자료 보존 실패·미확인 / 21 잔류 프로세스 / 22 후보 파일 변경·추가·삭제 / 23 예상 밖 FAIL(시험 불성립 포함)
           24 결과 없음 / 25 디스크 여유 부족
'기존에 알려진 FAIL'은 아래의 (시험, 점검) 쌍이 **기존과 같은 원인·조건**이고, 장애 주입 뒤 기존 정지 시한 이후의 비영 바퀴 출력이
하나도 없을 때뿐이다. 기록은 FAIL 그대로이며 PASS로 세지 않는다. 그 밖의 FAIL은 이름과 무관하게 중단한다."""
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MIN_FREE_GB = 5


def detected(detail, reason, limit_ms, ceiling_ms):
    """감지는 됐고 사유가 같으며, 늦은 정도가 기존 정지 시한(감지 한도 + 600 ms) 안일 때."""
    ms = re.search(r"'detect_ms': (\d+)", detail)
    return bool(ms) and ("'reason': '%s" % reason) in detail and limit_ms < int(ms.group(1)) <= ceiling_ms


# (시험, 점검): (주입 명령, 주입 뒤 이 시각[s] 이후 비영 출력 금지, detail이 기존과 같은 원인·조건인지)
KNOWN = {
    # 원인: Central이 먼저 RESTART_REQUIRED로 닫아 기대 사유(감시 없음)를 관측하지 못한다. 승인 성립·arm·이동이 없어야 한다.
    ('stop-gatenowatch', 'new_approval_rejected_for_expected_reason'): (
        'gate_restart_nowatch', 0.8,
        lambda d: "'armed': False" in d and 'SUCCEEDED' not in d and 'CENTRAL_BLOCKED:RESTART_REQUIRED' in d),
    # 원인: 새 참가자 발견 지연(미해결). 감지 한도 1.6 s / 4.0 s 초과, 정지 시한 2.2 s / 4.6 s 이내.
    ('clk-second', 'detected_with_expected_reason'): (
        'clock_second', 2.2, lambda d: detected(d, 'EDGE_SESSION_CHANGED', 1600, 2200)),
    ('clk-sensordup', 'detected_with_expected_reason'): (
        'authz sensor_plausible', 4.6, lambda d: detected(d, 'MULTIPLE_SENSOR_PUBLISHERS', 4000, 4600)),
}


def stop(code, why):
    print('REGRESS_GATE code=%d %s' % (code, why))
    sys.exit(code)


def moved_after(run, command, deadline):
    """주입 시각 + deadline 이후의 비영 바퀴 출력 수. 기록이 없거나 비어 있으면 None(근거 없음은 통과가 아니다)."""
    try:
        events = [line.split(' ', 1) for line in (run / 'events.txt').read_text().splitlines()]
        injected = next(float(t) for t, c in events if c == command)
        rows = [tuple(map(float, line.split(','))) for line in (run / 'edge_out.csv').read_text().split() if line.count(',') == 2]
    except (OSError, ValueError, StopIteration):
        return None
    if not rows:
        return None
    return sum(1 for t, v, w in rows if t > injected + deadline and (abs(v) > 1e-4 or abs(w) > 1e-4))


def check_candidate(base):
    h = subprocess.run(['sha256sum', '-c', '--quiet', str(base)], cwd=ROOT, capture_output=True, text=True)
    if h.returncode != 0:
        stop(22, 'candidate files changed or hash file unreadable: %s' % (h.stdout + h.stderr)[:200])
    listed = {line.split('  ', 1)[1] for line in base.read_text().splitlines() if '  ' in line}
    now = {p.relative_to(ROOT).as_posix() for top in ('candidate', 'tests') for p in (ROOT / top).rglob('*')
           if p.is_file() and '__pycache__' not in p.parts}
    added = sorted(f for f in now - listed if not f.startswith('candidate/central/runs/'))      # 실행 산출물 위치만 예외
    if added:
        stop(22, 'files added to candidate: %s' % added[:5])


def check_results(run):
    name = re.sub(r'-t\d+$', '', run.name).split('-', 1)[-1]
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
        if rule is None or not rule[2](c.get('detail', '')):
            stop(23, 'unexpected FAIL %s: %s' % (c['name'], c.get('detail', '')[:200]))
        moved = moved_after(run, rule[0], rule[1])
        if moved != 0:
            stop(23, 'known FAIL %s but wheel output after %.1f s: %s' % (c['name'], rule[1], 'no records' if moved is None else moved))
        known.append(c['name'])
    print('REGRESS_GATE code=0 run=%s checks=%d known_fail=%s' % (run.name, len(checks), known or 'none'))


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    rules_only = sys.argv[1] == '--rules-only'
    run = Path(sys.argv[2] if rules_only else sys.argv[1])
    run = run if run.is_absolute() else ROOT / run
    if rules_only:
        print('REGRESS_GATE rules-only: candidate, evidence, leak and disk are not checked')
        check_results(run)
        return
    base = Path(sys.argv[2])
    base = base if base.is_absolute() else ROOT / base
    free = shutil.disk_usage(ROOT).free / 1e9
    if free < MIN_FREE_GB:
        stop(25, 'disk free %.1f GB < %d' % (free, MIN_FREE_GB))
    check_candidate(base)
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
    check_results(run)


if __name__ == '__main__':
    main()
