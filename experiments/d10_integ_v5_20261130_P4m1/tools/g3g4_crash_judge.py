#!/usr/bin/env python3
"""G3·G4 조건부 '나'안(사용자 2026-11-29): 실행 한 번의 충돌·비정상 종료를 시점과 영향으로 나눈다. 점검·안전 판정은 verify_run이 한다.

사용: g3g4_crash_judge.py <실행 폴더> <시작 epoch> <끝 epoch> <proc_watch 결과>
종료값
  0  비정상 종료 없음
  11 비정상 종료(충돌 포함)가 있으나 **모두** 정상 정지·승인 폐기·필수 증거 확보 **뒤의 정리 단계**로 증명됨 → 그 실행 FAIL, 다음 시나리오 가능
  10 정리 단계로 증명되지 않는 충돌(시험 중·불명·대응 불가·원자료 수집기 충돌) → 즉시 중단
  13 시험 중·시점 불명의 예외 종료, 전제(영출력·승인 폐기) 불충족, 판정 뒤 비영 출력 → 즉시 중단
  12 근거 부족(커널·apport 기록, 시점 파일, 프로세스 관측) → 즉시 중단
'정리 단계' 증명: 그 프로세스가 경계(그래프는 result.json, Edge는 resources.txt) **뒤까지 살아 있는 것이 관측**됐다. 예외 줄은 그에 더해 경계 뒤에
처음 보였어야 한다. 재시작 시나리오의 첫 그래프 종료는 판정 전이므로 시험 중이다.
그래프 로그의 예외·충돌 줄도 같은 규칙으로 본다(프로세스가 살아남아도, 종료는 나중이어도 줄이 판정 전에 보였으면 시험 중이다).
제어 사슬의 필수 프로세스(ESSENTIAL)가 Edge 종료 신호 전에 사라졌으면 기록이 없어도 시험 중 종료로 본다.
"""
import datetime
import json
import re
import subprocess
import sys
from pathlib import Path

DIED = re.compile(r"\[(?P<name>[^\]]+)\]: process has died \[pid (?P<pid>\d+), exit code (?P<code>-?\d+), cmd '(?P<cmd>[^']*)")
STARTED = re.compile(r"\[(?P<name>[^\[\]]+-\d+)\]: process started with pid \[(?P<pid>\d+)\]")
PREFIX = re.compile(r'\[(?P<name>[^\[\]]+-\d+)\] ')
EDGE_SCRIPT = {'mock.log': 'mock_edge.py', 'safety.log': 'stall_detector_node.py', 'relay.log': 'edge_watchdog_relay.py',
               'watchdog.log': 'watchdog_distributed.py', 'net.log': 'central_net.py', 'ingest.log': 'clock_ingest_node',
               'clock.log': 'edge_clock_reporter.py', 'wd_observer.log': 'wd_observer.py', 'gate.log': 'edge_command_gate',
               'codec.log': 'depth_codec', 'pcap.log': 'pcap_meta.py', 'edge_auth_observer.log': 'edge_auth_observer.py'}
RECORDERS = ('pcap_meta.py', 'edge_auth_observer.py')   # [V3e] Edge 관측기도 원자료 생산자(Claude-04 합의)                     # 원자료를 만드는 프로세스의 충돌은 증거를 믿을 수 없게 한다
# i1·i1r 시나리오에서 run_vnet.sh가 항상 띄우고 시험 끝까지 살아 있어야 하는 제어 사슬(central_net은 재시작 뒤의 마지막 것)
ESSENTIAL = ('mock_edge.py', 'stall_detector_node.py', 'watchdog_distributed.py', 'edge_watchdog_relay.py', 'edge_command_gate', 'central_net.py')
SLACK_S = 0.35


def crash_lines(text):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests/vnet'))   # 기준선의 충돌 문구 목록을 그대로 쓴다
    import acl_verdict
    return acl_verdict.crash_lines(text, 1)


def runs_script(p, name):
    """그 프로세스가 name을 **실행**하는가. 인자에 이름만 들어 있는 프로세스(예: Watchdog의 노드 목록, sha256sum)는 아니다."""
    argv = p.get('cmd', '').split()
    if not argv:
        return False
    first = argv[0].rsplit('/', 1)[-1]
    return first == name or (first.startswith('python') and any(a.rsplit('/', 1)[-1] == name for a in argv[1:]))


def designed_ikill_exit(run):
    """[V3c 2026-11-30] '-ikill' 실행에서만: 시험이 수신부를 SIGKILL(ingest_kill)한 뒤 1.0 s 안에 짝 실행기가 central_net을 닫았다는
    **기록이 둘 다 있을 때** 그 central_net 종료를 설계된 종료로 본다(M6c4 smoke 판정기의 ikill 규칙과 같은 취지: 시계 증거 장애의 fail-closed).
    기록이 없거나 시각이 어긋나면 None(= 일반 판정, 시험 중 종료로 남는다)."""
    run = Path(run)
    if not run.name.endswith('-ikill'):
        return None
    try:
        kill = [float(l.split()[0]) for l in (run / 'events.txt').read_text().splitlines() if l.split()[1:2] == ['ingest_kill']]
        close = [float(m.group(1)) for m in re.finditer(r'clock_pair: ingest exited rc=-9, closing central_net after [0-9.]+ s t_wall=([0-9.]+)',
                                                         (run / 'net.log').read_text(errors='replace'))]
    except (OSError, ValueError, IndexError):
        return None
    if len(kill) == 1 and len(close) == 1 and 0.0 <= close[0] - kill[0] <= 1.0:
        return {'source': 'net.log', 'process': 'central_net.py', 'text': 'DESIGNED_CLOSE_AFTER_INGEST_KILL %.3f s' % (close[0] - kill[0])}
    return None


def kernel_events(start, end):
    p = subprocess.run(['journalctl', '-k', '--since', '@%d' % start, '--until', '@%d' % (end + 5), '-o', 'short-unix', '--no-pager'],
                       capture_output=True, text=True, timeout=60)
    if p.returncode != 0:
        raise OSError('journalctl rc=%d' % p.returncode)
    out = []
    for line in p.stdout.splitlines():
        m = re.match(r'(\d+\.\d+) \S+ kernel: (?:traps: )?(\S+?)\[(\d+)\].*', line)
        if m and re.search(r'segfault|general protection|traps:', line):
            out.append({'source': 'kernel', 't': float(m.group(1)), 'host_pid': int(m.group(3)), 'text': line[:260]})
    return out


def apport_events(start, end, path='/var/log/apport.log'):
    out = []
    with open(path, errors='replace') as f:
        for line in f:
            m = re.search(r'\(pid \d+\) (\w{3} \w{3} +\d+ [\d:]{8} \d{4}): host pid (\d+) crashed', line)
            if m:
                t = datetime.datetime.strptime(m.group(1), '%a %b %d %H:%M:%S %Y').timestamp()
                if start - 1 <= t <= end + 5:
                    out.append({'source': 'apport', 't': t, 'host_pid': int(m.group(2)), 'text': line.strip()[:200]})
    return out


def wheel_rows(run):
    return [(float(r[0]), abs(float(r[1])) > 1e-6 or abs(float(r[2])) > 1e-6)
            for r in (line.split(',') for line in (run / 'edge_out.csv').read_text().split())]


def final_state(run, judged):
    try:
        tail = [r for r in wheel_rows(run) if r[0] >= judged - 2.0]
        gaps = max((b[0] - a[0] for a, b in zip(tail, tail[1:])), default=None)
        stopped = len(tail) >= 20 and not any(r[1] for r in tail) and gaps is not None and gaps <= 0.2
        gate = None
        for line in (run / 'driver_topics.jsonl').read_text().splitlines():
            row = json.loads(line)
            if row.get('topic') == 'gate' and row.get('t', 0) <= judged:
                gate = row
        revoked = gate is not None and gate['data'].get('armed') is False and not gate['data'].get('arm_pending')
        return stopped and revoked, {'stopped': stopped, 'revoked': revoked}
    except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
        return False, {'error': type(exc).__name__}


def judge(run, start, end, watch):
    run = Path(run)
    report = {'run': run.name, 'cleanup': [], 'crash_unproven': [], 'exception_unproven': [], 'problems': [], 'designed_exits': []}
    marks = {}
    for key, name in (('judged', 'result.json'), ('edge', 'resources.txt')):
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
    events = []
    for reader in (kernel_events, apport_events):
        try:
            events += reader(start, end)
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            report['problems'].append('%s_UNREADABLE:%s' % (reader.__name__, type(exc).__name__))
    logs = sorted(run.glob('*.log')) + [p for p in [run.parent / (run.name + '.console.log')] if p.is_file()]
    graph_pids = set()
    for log in logs:
        if log.name.startswith('central'):
            graph_pids |= {int(m.group('pid')) for m in STARTED.finditer(log.read_text(errors='replace'))}
    by_host = {p['pid']: p for p in procs}

    def boundary_of(p):
        return 'judged' if p and graph_pids & set(p.get('nspid', [])) else 'edge'

    def proven(p, key, t_seen=None, need_seen=False):
        b = marks.get(key)
        if p is None or b is None or p.get('last_wall') is None:
            return False
        if need_seen:
            return t_seen is not None and t_seen >= b and p['last_wall'] >= b - SLACK_S
        return p['last_wall'] >= b                          # 경계 뒤까지 살아 있었다 → 종료는 경계 뒤다

    def put(ok, row, crash):
        report['cleanup' if ok else 'crash_unproven' if crash else 'exception_unproven'].append(row)

    for e in events:
        p = by_host.get(e['host_pid'])
        recorder = bool(p) and any(r in p['cmd'] for r in RECORDERS)
        put(not recorder and proven(p, boundary_of(p)), {**e, 'process': p['cmd'] if p else 'NOT_ATTRIBUTED'}, True)

    def first_seen(name, text):
        return next((x['t_seen'] for x in seen if x['file'] == name and x['text'] == text[:400]), None)

    def latest(script):
        found = [p for p in procs if script and runs_script(p, script)]
        return max(found, key=lambda x: x.get('last_wall', 0)) if found else None

    def graph_process(name, ns):
        found = [p for p in procs if ns in p.get('nspid', []) and name.rsplit('-', 1)[0] in p['cmd']]
        return found[0] if len(found) == 1 else None

    for log in logs:
        lines = log.read_text(errors='replace').splitlines()
        central, console = log.name.startswith('central'), log.name.endswith('console.log')
        script = EDGE_SCRIPT.get(log.name)
        started = {}                                  # 그래프 로그: 지금 줄까지의 이름 → pid(같은 파일의 재시작 대응)
        for i, line in enumerate(lines):
            m = STARTED.search(line)
            if m:
                started[m.group('name')] = int(m.group('pid'))
            m = DIED.search(line)
            if m:
                code, ns = int(m.group('code')), int(m.group('pid'))
                if code == 0:
                    continue
                p = graph_process(m.group('name'), ns)
                row = {'source': log.name, 'process': m.group('name'), 'exit_code': code, 'text': line[:200]}
                if code < 0:
                    put(proven(p, 'judged'), row, True)
                else:
                    put(proven(p, 'judged', first_seen(log.name, line), True), row, False)
                continue
            crash = bool(crash_lines(line))
            trace = 'Traceback (most recent' in line[:90]
            if not crash and not trace:
                continue
            if central:
                prefix = PREFIX.match(line)
                name = prefix.group('name') if prefix else None
                p = graph_process(name, started[name]) if name in started else None
                ok = proven(p, 'judged', first_seen(log.name, line), True)
                who = name or 'NOT_ATTRIBUTED'
            else:
                p = latest(script)
                key = 'judged' if log.name == 'driver.log' else 'edge'
                ok = not console and script not in RECORDERS and proven(p, key, first_seen(log.name, line), True)
                who = script or 'NOT_ATTRIBUTED'
            if crash:
                put(ok, {'source': log.name, 'process': who, 'text': line.strip()[:200]}, True)
            else:
                tail = next((x for x in lines[i + 1:] if re.match(r'(\[[^\]]+\] )?[A-Za-z_][\w.]*(Error|Exception|Interrupt)\b', x)), '')
                put(ok, {'source': log.name, 'process': who, 'text': tail[:200] or line[:200]}, False)
    designed = designed_ikill_exit(run)           # [V3c] 시계 수신부 강제 종료 시험의 설계된 central_net 닫힘(fail-closed)
    if designed:
        report['designed_exits'] = [designed]
    if 'edge' in marks and procs:
        for script in ESSENTIAL:
            if designed and script == 'central_net.py':
                continue
            p = latest(script)
            if p is None:
                report['problems'].append('ESSENTIAL_NOT_OBSERVED:%s' % script)
            elif p.get('last_wall', 0) < marks['edge'] - SLACK_S:
                report['exception_unproven'].append({'source': 'process_watch', 'process': script,
                                                     'text': 'ESSENTIAL_EXITED_BEFORE_CLEANUP %.2f s' % (marks['edge'] - p.get('last_wall', 0))})
    ready, why = final_state(run, marks['judged']) if 'judged' in marks else (False, {'error': 'no judged mark'})
    report['final_state'] = why
    try:
        report['nonzero_after_judged'] = sum(r[1] for r in wheel_rows(run) if r[0] >= marks.get('judged', 0))
    except (OSError, ValueError, IndexError):
        report['problems'].append('NO_WHEEL_RECORD')
        report['nonzero_after_judged'] = None
    abnormal = report['cleanup'] or report['crash_unproven'] or report['exception_unproven']
    if report['problems']:
        code = 12
    elif report['crash_unproven']:
        code = 10
    elif report['exception_unproven'] or report['nonzero_after_judged'] or (abnormal and not ready):
        code = 13
    else:
        code = 11 if abnormal else 0
    report['verdict_code'] = code
    return code, report


def main(run, start, end, watch):
    code, report = judge(run, float(start), float(end), watch)
    out = Path(run).parent / (Path(run).name + '.crash.json')
    if not out.exists():
        out.write_text(json.dumps(report, ensure_ascii=False, indent=1))
    print('CRASH_JUDGE run=%s code=%d cleanup=%d crash_unproven=%d exception_unproven=%d final=%s problems=%s'
          % (report['run'], code, len(report['cleanup']), len(report['crash_unproven']), len(report['exception_unproven']),
             report.get('final_state'), report['problems']))
    for kind in ('crash_unproven', 'exception_unproven', 'cleanup'):
        for e in report[kind][:12]:
            print('  %s %s %s | %s' % (kind, e.get('source'), str(e.get('process'))[:80], e.get('text', '')[:140]))
    return code


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:5]))
