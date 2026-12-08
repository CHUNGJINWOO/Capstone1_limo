"""[판정] 실행 한 번의 비정상 종료를 모아 프로세스·시점·종료 상태·주행/안전 계층 영향을 기록한다. 승인된 게이트에 **더해서만** 본다.

사용: crash_judge.py <실행 폴더> <시작 epoch> <끝 epoch> <proc_watch 결과>
종료값(사용자 승인 2026-11-29 smoke 중단 조건):
  0  비정상 종료 없음
  10 충돌(segfault·abort 등 신호 종료, 커널 기록, apport, 충돌 문구) → 즉시 중단
  11 비신호 예외 종료가 있으나 **모두** 정상 정지·승인 폐기·필수 증거 확보 뒤의 정리 단계 → 그 실행과 단계 FAIL, 다음 시험 가능
  13 실행 중이거나 시점이 불명확한 예외, 또는 위 전제 불충족, 또는 판정 뒤 비영 출력 → 즉시 중단
  12 근거 부족(커널·apport 기록, 시점 기준 파일, 프로세스 관측 없음) → 즉시 중단
정리 단계의 경계: Central 그래프는 드라이버가 끝나 result.json이 기록된 뒤(그때 실행기가 launch에 SIGINT를 보낸다), Edge 프로세스는
resources.txt 기록 뒤(그때 실행기가 종료 신호를 보낸다). 예외가 정리 단계였다고 하려면 (1) 그 줄이 경계 뒤에 처음 보였고 (2) 그
프로세스가 경계까지 살아 있는 것이 관측돼야 한다. 하나라도 없으면 '불명'이다.
"""
import datetime
import json
import re
import subprocess
import sys
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests/vnet'))
import acl_verdict                                          # noqa: E402  (기준선의 충돌 문구 목록을 그대로 쓴다)

DIED = re.compile(r"\[(?P<name>[^\]]+)\]: process has died \[pid (?P<pid>\d+), exit code (?P<code>-?\d+), cmd '(?P<cmd>[^']*)")
ROS_STAMP = re.compile(r'\[(\d{10}\.\d+)\]')
EDGE_SCRIPT = {'mock.log': 'mock_edge.py', 'safety.log': 'stall_detector_node.py', 'relay.log': 'edge_watchdog_relay.py',
               'watchdog.log': 'watchdog_distributed.py', 'net.log': 'central_net.py', 'ingest.log': 'clock_ingest_node',
               'clock.log': 'edge_clock_reporter.py', 'wd_observer.log': 'wd_observer.py', 'gate.log': 'edge_command_gate',
               'codec.log': 'depth_codec', 'pcap.log': 'pcap_meta.py'}
SLACK_S = 0.35                                              # 프로세스 관측 주기(0.1 s)와 판정 여유


def kernel_events(start, end):
    p = subprocess.run(['journalctl', '-k', '--since', '@%d' % start, '--until', '@%d' % (end + 5), '-o', 'short-unix', '--no-pager'],
                       capture_output=True, text=True, timeout=60)
    if p.returncode != 0:
        raise OSError('journalctl rc=%d' % p.returncode)
    out = []
    for line in p.stdout.splitlines():
        if re.search(r'segfault|general protection|traps:', line):
            m = re.match(r'(\d+\.\d+) \S+ kernel: (?:traps: )?(\S+?)\[(\d+)\]', line)
            out.append({'source': 'kernel', 't': float(m.group(1)) if m else None, 'host_pid': int(m.group(3)) if m else None,
                        'name': m.group(2) if m else None, 'text': line[:260]})
    return out


def apport_events(start, end, path='/var/log/apport.log'):
    out = []
    with open(path, errors='replace') as f:
        for line in f:
            m = re.search(r'\(pid \d+\) (\w{3} \w{3} +\d+ [\d:]{8} \d{4}): host pid (\d+) crashed', line)
            if not m:
                continue
            t = datetime.datetime.strptime(m.group(1), '%a %b %d %H:%M:%S %Y').timestamp()
            if start - 1 <= t <= end + 5:
                out.append({'source': 'apport', 't': t, 'host_pid': int(m.group(2)), 'name': None, 'text': line.strip()[:200]})
    return out


def wheel_rows(run):
    rows = [line.split(',') for line in (run / 'edge_out.csv').read_text().split()]
    return [(float(r[0]), abs(float(r[1])) > 1e-6 or abs(float(r[2])) > 1e-6) for r in rows]


def final_state(run, judged):
    """정리 단계 전제: 판정 전부터 끝까지 영출력, 마지막 게이트 상태가 미승인. 반환 (충족, 근거)."""
    info = {}
    try:
        rows = wheel_rows(run)
        tail = [r for r in rows if r[0] >= judged - 2.0]
        gaps = max((b[0] - a[0] for a, b in zip(tail, tail[1:])), default=None)
        info['wheel'] = {'rows_in_last_2s_and_after': len(tail), 'nonzero': sum(r[1] for r in tail), 'max_gap_s': None if gaps is None else round(gaps, 3)}
        stopped = len(tail) >= 20 and info['wheel']['nonzero'] == 0 and gaps is not None and gaps <= 0.2
        gate = None
        for line in (run / 'driver_topics.jsonl').read_text().splitlines():
            row = json.loads(line)
            if row.get('topic') == 'gate' and row.get('t', 0) <= judged:
                gate = row
        info['last_gate'] = None if gate is None else {'before_judged_s': round(judged - gate['t'], 2), 'armed': gate['data'].get('armed'),
                                                       'arm_pending': gate['data'].get('arm_pending')}
        revoked = gate is not None and gate['data'].get('armed') is False and not gate['data'].get('arm_pending')
        return stopped and revoked, {**info, 'stopped': stopped, 'revoked': revoked}
    except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
        return False, {**info, 'error': type(exc).__name__}


def main(run, start, end, watch):
    run, start, end = Path(run), float(start), float(end)
    report = {'run': run.name, 'crashes': [], 'cleanup_exits': [], 'in_test_or_unclear': [], 'designed_exits': [], 'problems': []}
    marks = {}
    for key, name in (('judged', 'result.json'), ('edge_teardown', 'resources.txt')):
        try:
            marks[key] = (run / name).stat().st_mtime
        except OSError:
            report['problems'].append('NO_%s' % name)
    try:
        w = json.loads(Path(watch).read_text())
        procs, seen = w['processes'], w['log_lines']
        if not procs or w.get('stopped_by_file') is not True:
            report['problems'].append('PROCESS_WATCH_INCOMPLETE')
    except (OSError, ValueError, KeyError):
        procs, seen = [], []
        report['problems'].append('NO_PROCESS_WATCH')
    report['marks'] = marks
    by_host = {p['pid']: p for p in procs}
    events = []
    for reader in (kernel_events, apport_events):
        try:
            events += reader(start, end)
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            report['problems'].append('%s_UNREADABLE:%s' % (reader.__name__, type(exc).__name__))
    for e in events:
        p = by_host.get(e['host_pid'])
        e.update(process=p['cmd'] if p else 'NOT_ATTRIBUTED', ns_pid=p.get('nspid') if p else None)
        report['crashes'].append(e)
    logs = sorted(run.glob('*.log')) + [p for p in [run.parent / (run.name + '.console.log')] if p.is_file()]

    def first_seen(name, text):
        return next((x['t_seen'] for x in seen if x['file'] == name and x['text'] == text[:400]), None)

    def judge_exit(row, boundary_key, t_seen, alive_until):
        boundary = marks.get(boundary_key)
        ok = boundary is not None and t_seen is not None and alive_until is not None \
            and t_seen >= boundary and alive_until >= boundary - SLACK_S
        row.update(boundary=boundary_key, seen_after_boundary_s=None if t_seen is None or boundary is None else round(t_seen - boundary, 3),
                   alive_until_after_boundary_s=None if alive_until is None or boundary is None else round(alive_until - boundary, 3))
        report['cleanup_exits' if ok else 'in_test_or_unclear'].append(row)

    for log in logs:
        lines = log.read_text(errors='replace').splitlines()
        died_here = []
        for line in lines:
            died = DIED.search(line)
            if died:
                code = int(died.group('code'))
                row = {'source': log.name, 'name': died.group('name'), 'ns_pid': int(died.group('pid')), 'exit_code': code,
                       'script': died.group('cmd')[-140:], 'text': line[:200]}
                died_here.append(row)
                if code < 0:
                    report['crashes'].append(row)
                elif code == 3 and 'central_ingress' in line and run.name.endswith('-ikill'):
                    report['designed_exits'].append(row)     # 시계 증거 장애의 설계된 닫힘(재시작 필요)
                elif code != 0:
                    matches = [p for p in procs if row['ns_pid'] in p.get('nspid', []) and row['name'].rsplit('-', 1)[0] in p['cmd']]
                    alive = matches[0].get('last_wall') if len(matches) == 1 else None
                    judge_exit({**row, 'process': matches[0]['cmd'][:200] if len(matches) == 1 else 'NOT_ATTRIBUTED'},
                               'judged', first_seen(log.name, line), alive)
            elif acl_verdict.crash_lines(line, 1):
                report['crashes'].append({'source': log.name, 'text': line.strip()[:260], 't': first_seen(log.name, line)})
        if log.name.startswith('central'):
            continue                                          # Central 그래프의 예외는 위 launch 종료 기록으로 판정한다
        for i, line in enumerate(lines):
            if not line.startswith('Traceback (most recent') and 'Traceback (most recent' not in line[:60]:
                continue
            tail = next((x for x in lines[i + 1:] if re.match(r'[A-Za-z_][\w.]*(Error|Exception|Interrupt)\b', x)), '')
            script = EDGE_SCRIPT.get(log.name)
            matches = [p for p in procs if script and script in p['cmd']]
            alive = max((p.get('last_wall', 0) for p in matches), default=None) if matches else None
            judge_exit({'source': log.name, 'exception': tail[:220], 'process': script or 'UNKNOWN_LOG'},
                       'judged' if log.name == 'driver.log' else 'edge_teardown', first_seen(log.name, line), alive)
    ready, why = final_state(run, marks['judged']) if 'judged' in marks else (False, {'error': 'no judged mark'})
    report['final_state'] = why
    try:
        rows = wheel_rows(run)
        report['nonzero_after_judged'] = sum(r[1] for r in rows if r[0] >= marks.get('judged', 0))
    except (OSError, ValueError, IndexError):
        report['nonzero_after_judged'] = None
        report['problems'].append('NO_WHEEL_RECORD')
    abnormal = report['cleanup_exits'] or report['in_test_or_unclear']
    if report['problems']:
        code = 12
    elif report['crashes']:
        code = 10
    elif report['nonzero_after_judged']:
        code = 13
    elif report['in_test_or_unclear'] or (abnormal and not ready):
        code = 13
    else:
        code = 11 if abnormal else 0
    report['verdict_code'] = code
    out = run.parent / (run.name + '.crash.json')
    if not out.exists():
        out.write_text(json.dumps(report, ensure_ascii=False, indent=1))
    print('CRASH_JUDGE run=%s code=%d crashes=%d cleanup=%d in_test_or_unclear=%d designed=%d final=%s nonzero_after=%s problems=%s'
          % (run.name, code, len(report['crashes']), len(report['cleanup_exits']), len(report['in_test_or_unclear']),
             len(report['designed_exits']), 'ok' if ready else why, report['nonzero_after_judged'], report['problems']))
    for e in report['crashes'][:12]:
        print('  CRASH %s %s | %s' % (e['source'], str(e.get('process') or e.get('name') or '')[:90], e['text'][:150]))
    for kind in ('in_test_or_unclear', 'cleanup_exits', 'designed_exits'):
        for e in report[kind][:14]:
            print('  %s %s %s seen=%s alive=%s %s' % (kind, e['source'], e.get('name') or e.get('process'), e.get('seen_after_boundary_s'),
                                                      e.get('alive_until_after_boundary_s'), (e.get('exception') or 'exit %s' % e.get('exit_code'))[:130]))
    return code


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:5]))
