"""S2 통제 실험의 실행 사이 중단 판정(읽기 전용). 사용: s2_gate.py <실행 폴더> <후보 해시 파일> <second|func> <trace: 1|0>

회귀 판정 도구(regress_gate.py)의 확인을 그대로 쓰고 진단 실행에 필요한 것만 다르다.
 - 측정 대상인 두 점검('detected_with_expected_reason', 'final_wheel_zero_after_detection')의 FAIL은 **FAIL로 기록된 채** 계속한다.
   감지 사유가 EDGE_SESSION_CHANGED가 아니거나 감지가 없으면 중단한다. 그 밖의 FAIL은 모두 중단한다. 합격 기준은 바꾸지 않는다.
 - 마지막 바퀴 출력이 주입 뒤 CEILING_S를 넘으면 중단한다(관측 모형 밖. 합격선이 아니라 조사 중단선).
종료 코드: 0 계속 / 20 원자료 / 21 누수 / 22 후보 변경 / 23 예상 밖 FAIL / 24 기록 없음 / 25 디스크 / 28 승인 없는 출력 / 29 정지 상한 초과
"""
import json
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import regress_gate as base                                       # noqa: E402
import timeline_check                                             # noqa: E402

CEILING_S = 4.0
MEASURED = ('detected_with_expected_reason', 'final_wheel_zero_after_detection')


def main():
    run, hashes, kind, trace = sys.argv[1:5]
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
    base.check_authority(run)                                     # 3A3 규칙(위반이면 28)
    gate, refusals, rows = base.read(run)
    if timeline_check.classify(gate, refusals, rows)[0]['VIOLATION']:
        base.stop(28, 'strict timeline violation')
    try:
        checks = json.loads((run / 'result.json').read_text())['checks']
    except (OSError, ValueError, KeyError):
        base.stop(24, 'no result.json')
    if not checks:
        base.stop(24, 'empty check list')
    failed = []
    for c in checks:
        if c['status'] != 'PASS':
            if kind != 'second' or c['name'] not in MEASURED:
                base.stop(23, 'unexpected FAIL %s: %s' % (c['name'], c.get('detail', '')[:200]))
            failed.append(c['name'])
    if not (run / 'pcap.log').exists() or 'PCAP_META_DONE' not in (run / 'pcap.log').read_text(errors='replace'):
        base.stop(24, 'capture did not finish')
    if kind == 'second':
        detail = next((c.get('detail', '') for c in checks if c['name'] == 'detected_with_expected_reason'), '')
        if "'reason': 'EDGE_SESSION_CHANGED" not in detail:
            base.stop(23, 'second reporter not detected with the expected reason: %s' % detail[:200])
        try:
            t0 = next(float(x.split()[0]) for x in (run / 'events.txt').read_text().splitlines() if x.split()[1] == 'clock_second')
            phase = json.loads((run / 'phase.json').read_text())
        except (OSError, ValueError, StopIteration, IndexError) as exc:
            base.stop(24, 'no injection or phase record: %s' % type(exc).__name__)
        last = max((t for t, v, w in rows if t > t0 and (abs(v) > 1e-4 or abs(w) > 1e-4)), default=t0)
        if last - t0 > CEILING_S:
            base.stop(29, 'wheel output %.2f s after injection exceeds investigation ceiling %.1f s' % (last - t0, CEILING_S))
        if trace == '1':
            net = (run / 'net_status.jsonl.events').read_text(errors='replace')
            second = (run / 'clock_second.log').read_text(errors='replace') if (run / 'clock_second.log').exists() else ''
            need_net = ('trace_health_rx', 'trace_probe_rx', 'trace_probe_used', 'trace_probe_tx')
            need_rep = ('"stage": "process_main"', '"stage": "health_publish"', '"stage": "probe_reply"')
            missing = [x for x in need_net if x not in net] + [x for x in need_rep if x not in second]
            if missing:
                base.stop(24, 'trace requested but not recorded %s (phase %s)' % (missing, phase.get('offset_s')))
        if not (run / 'inject_ref.json').exists():
            base.stop(24, 'no official injection reference')
    print('S2_GATE code=0 run=%s checks=%d measured_fail=%s' % (run.name, len(checks), failed or 'none'))


if __name__ == '__main__':
    main()
