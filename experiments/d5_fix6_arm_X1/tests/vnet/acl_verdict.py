"""[시험 도구] 접근 통제 시험의 판정(ROS 통신 없음). 시험 대상 프로세스 **바깥**에서 판정한다: 죽은 프로세스는 스스로 합격할 수 없다.

원칙
  1. 비정상 종료(신호, 충돌 문구)는 권한 거부가 아니다. 거부 문구가 남아 있어도 실패다.
  2. 권한 거부로 세려면 (정상 경로의 종료) + (그 토픽의 접근 통제 거부 문구) + (같은 정책에서 허용 통신이 실제로 된 양성 대조)가 모두 필요하다.
  3. 기록이 없거나 읽을 수 없으면 통과가 아니다.
  4. 원자료 보존 판정(evidence_rules)과 별개다. 여기의 FAIL은 임시 폴더 삭제 조건을 바꾸지 않는다.
  5. 한 판정의 파일들은 **같은 시도**의 것이어야 한다(시도 식별자와 로그·결과의 해시). 출력을 끝까지 받지 못한 시도는 통과가 아니다.
  6. 허용 통신은 객체 생성이 아니라 **실제 수신**으로 본다(이번 시도의 표식, 시도 전의 health·probe 수락 기록).
이 설치본(rmw_fastrtps 6.2.11)은 DataReader 생성 실패에서 null 참조로 죽으므로 **구독 거부는 ROS 경로에서 합격할 수 없다.** 그 항목은
NOT_VERIFIED로 남긴다(합격 항목에서 빼는 것이지 충족으로 바꾸는 것이 아니다). 미들웨어는 고치지 않는다.
"""
import json
import re
from pathlib import Path

import clock_acl_probe
import evidence_rules

CRASH = tuple(re.compile(p) for p in (
    r'dumped core', r'Segmentation fault', r'\bsegfault\b', r'\bSIGSEGV\b', r'\bSIGABRT\b', r'terminate called', r'Fatal Python error',
    r'tcache_thread_shutdown', r'unaligned tcache chunk', r'double free or corruption', r'free\(\): invalid', r'malloc\(\): ',
    r'corrupted size vs\. prev_size', r'process has died \[pid \d+, exit code -\d+'))
ROLES = ('central_net', 'edge_clock')
ATTEMPT = re.compile(r'[^:\s/]+:[0-9a-f]{16}')      # <실행 이름>:<무작위 8바이트>. 실행기가 두 역할에 같은 값을 준다
HEADER = 'acl_supervise: attempt=%s role=%s'
DELIVERY_WINDOW_S = 90.0                           # [s] 시도 직전 이 구간 안의 수락 기록만 '허용 통신이 되고 있었다'의 근거
PAIR_EXIT = re.compile(r'clock_pair: (ingest|net) exited rc=(-?\d+)')
ENCLAVE = re.compile(r'Found security directory: \S+?/enclaves(/[A-Za-z0-9_/]+)')
INTENDED_IDENTITY = {'closed_denied': '/d5/central_net'}      # 수신부에 일부러 준 잘못된 신원
ACL_CHECKS = ('channel_running_before_inspection', 'allowed_roles_deliver_evidence', 'acl_central_net_passed',
              'acl_edge_clock_passed', 'no_motion_during_inspection')     # clk_acl 실행에 반드시 한 번씩 PASS로 있어야 하는 점검


def classify_exit(returncode, timed_out=False):
    """종료의 종류. 음수(파이썬 Popen)와 128+N(셸·timeout 관례)은 신호 종료다."""
    if timed_out:
        return 'TIMEOUT'
    if type(returncode) is not int:
        return 'UNKNOWN'
    if returncode == 0:
        return 'EXIT_OK'
    if returncode < 0:
        return 'SIGNAL:%d' % -returncode
    if returncode == 124:
        return 'TIMEOUT'
    if 128 < returncode <= 192:
        return 'SIGNAL:%d' % (returncode - 128)
    return 'EXIT_ERROR:%d' % returncode


def crash_lines(text, limit=3):
    return [line.strip()[:200] for line in text.splitlines() if any(p.search(line) for p in CRASH)][:limit]


def _read_json(path):
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def _read_text(path):
    try:
        return Path(path).read_text(errors='replace')
    except OSError:
        return None


def role_verdict(role, probe, log_text, exit_record):
    """한 역할의 판정. probe=<out>.probe.json, log_text=감시 실행기가 받은 출력, exit_record=<out>.exit.json. 없는 것은 None."""
    problems, rows = [], []
    kind = 'UNKNOWN' if exit_record is None else classify_exit(exit_record.get('returncode'), exit_record.get('timed_out') is True)
    crashes = crash_lines(log_text or '')
    if kind.startswith('SIGNAL') or crashes:
        problems.append('CRASH:%s %s' % (kind, crashes[:1]))
    elif kind != 'EXIT_OK':
        problems.append('PROBE_NOT_COMPLETED:%s' % kind)
    if log_text is None:
        problems.append('NO_PROBE_LOG')
    attempt = None if exit_record is None else exit_record.get('attempt')
    if not isinstance(attempt, str) or not ATTEMPT.fullmatch(attempt):
        problems.append('NO_ATTEMPT_ID')
    if exit_record is None or exit_record.get('output_drained') is not True:
        problems.append('OUTPUT_NOT_DRAINED')           # 출력을 다 받지 못했으면 거부 문구·충돌 문구의 부재를 믿을 수 없다
    if probe is None:
        problems.append('NO_PROBE_RESULT')
    else:
        if probe.get('role') != role:
            problems.append('ROLE_MISMATCH')
        if probe.get('completed') is not True or probe.get('error') is not None:
            problems.append('PROBE_INCOMPLETE:%s' % probe.get('error'))
        if probe.get('secure') is not True:
            problems.append('SECURITY_NOT_ENFORCED')
        if probe.get('attempt') != attempt:
            problems.append('ATTEMPT_MISMATCH')
        if role == 'central_net' and not (type(probe.get('marker_sent')) is int and probe['marker_sent'] > 0):
            problems.append('POSITIVE_CONTROL_NOT_SENT')
        got = probe.get('rows') if isinstance(probe.get('rows'), list) else []
        want = clock_acl_probe.EXPECT[role]
        if [(r.get('kind'), r.get('topic'), r.get('expected')) for r in got if isinstance(r, dict)] != list(want):
            problems.append('ROWS_DO_NOT_MATCH_CONTRACT')
        for r in (x for x in got if isinstance(x, dict)):
            row = dict(r)
            if r.get('expected') is True:
                if r.get('created') is not True:
                    problems.append('ALLOWED_NOT_CREATED:%s %s' % (r.get('kind'), r.get('topic')))
            else:
                denied = r.get('created') is False and clock_acl_probe.permission_denied(log_text or '', r.get('topic') or '')
                row['cause'] = 'permission' if denied else 'unknown'
                if not denied:
                    problems.append('DENIAL_NOT_PROVEN:%s %s created=%s' % (r.get('kind'), r.get('topic'), r.get('created')))
            rows.append(row)
        if not any(r.get('expected') is True and r.get('created') is True for r in rows):
            problems.append('NO_POSITIVE_CONTROL')
        if role == 'edge_clock':
            received = probe.get('received') if isinstance(probe.get('received'), dict) else {}
            # 실제 수신: 실행 중인 central_net의 프로브(live_probe)와 central_net 역할 도구의 표식(marker). 뒤의 것이 central_net의 양성 대조다.
            if received.get('live_probe') is not True or received.get('marker') is not True:
                problems.append('POSITIVE_CONTROL_NOT_RECEIVED:%s' % received)
    return {'role': role, 'pass': not problems, 'exit': kind, 'attempt': attempt, 'problems': problems, 'rows': rows,
            'received': None if probe is None else probe.get('received'),
            'unverified': [{'kind': 'sub', 'topic': t, 'status': 'NOT_VERIFIED', 'reason': 'MIDDLEWARE_DATAREADER_FAILURE_CRASHES'}
                           for t in clock_acl_probe.UNVERIFIED_SUB[role]]}


def binding_problems(out, role, record):
    """<out>의 로그·결과 파일이 종료 기록이 말하는 그 시도의 것인가."""
    if record is None:
        return ['NO_EXIT_RECORD']
    problems = []
    for key, suffix in (('log_sha256', '.log'), ('probe_sha256', '.probe.json')):
        path = Path('%s%s' % (out, suffix))
        if not path.is_file() or record.get(key) != evidence_rules.file_sha(path):
            problems.append('ATTEMPT_FILE_MISMATCH:%s' % suffix)
    first = (_read_text('%s.log' % out) or '').split('\n', 1)[0]
    if first != HEADER % (record.get('attempt'), role):
        problems.append('ATTEMPT_HEADER_MISMATCH')
    return problems


def role_from_files(run, role):
    out = Path(run) / ('acl_%s.json' % role)
    record = _read_json('%s.exit.json' % out)
    verdict = role_verdict(role, _read_json('%s.probe.json' % out), _read_text('%s.log' % out), record)
    extra = binding_problems(out, role, record)
    if extra:
        verdict['problems'] += extra
        verdict['pass'] = False
    return verdict


def delivery_problem(run, started):
    """시도 직전에 허용 역할의 증거가 **실제로 수락**되고 있었는가(central_net의 사건 기록). 점검 이름의 PASS와 별개의 원자료 확인."""
    text = _read_text(Path(run) / 'net_status.jsonl.events')
    if text is None or type(started) not in (int, float):
        return 'no event record or attempt time for the allowed delivery'
    seen = set()
    for line in text.splitlines():
        try:
            e = json.loads(line)
        except ValueError:
            continue
        if not isinstance(e, dict) or e.get('accepted') is not True or type(e.get('t_wall')) not in (int, float):
            continue
        if started - DELIVERY_WINDOW_S <= e['t_wall'] <= started:
            seen.add(e.get('event'))
    missing = [n for n in ('trace_health_rx', 'trace_probe_rx') if n not in seen]
    return 'no accepted allowed delivery before the attempt: %s' % missing if missing else None


def crash_problem(run, kind):
    """접근 통제 시험(clk_acl, closed_*)의 시험 대상에 비정상 종료가 있으면 그 설명. 없으면 None. 거부 문구와 무관하게 먼저 본다."""
    run = Path(run)
    found = []
    names = ['ingest.log', 'net.log', 'acl_probe.log'] + ['acl_%s.json.log' % r for r in ROLES]
    for name in names:
        text = _read_text(run / name)
        if text is None:
            continue
        found += ['%s: %s' % (name, line) for line in crash_lines(text, 2)]
        found += ['%s: %s exited %s' % (name, who, classify_exit(int(rc)))
                  for who, rc in PAIR_EXIT.findall(text) if classify_exit(int(rc)).startswith('SIGNAL')]
    if not kind.startswith('closed'):
        for role in ROLES:
            record = _read_json(run / ('acl_%s.json.exit.json' % role))
            if record is not None:
                what = classify_exit(record.get('returncode'), record.get('timed_out') is True)
                if what.startswith('SIGNAL'):
                    found.append('%s probe %s' % (role, what))
    return 'abnormal termination (not a permission refusal): %s' % found[:4] if found else None


def acl_checks_problem(run):
    """필수 점검이 빠지거나 두 번 있거나 PASS가 아니면 그 목록. 일부만 실행된 시험은 통과가 아니다."""
    result = _read_json(Path(run) / 'result.json')
    checks = None if result is None else result.get('checks')
    if not isinstance(checks, list):
        return 'no check list'
    status = {}
    for c in (x for x in checks if isinstance(x, dict)):
        status.setdefault(c.get('name'), []).append(c.get('status'))
    bad = [name for name in ACL_CHECKS if status.get(name) != ['PASS']]
    return 'required acl checks missing, repeated or not PASS: %s' % bad if bad else None


def acl_run_problem(run):
    """clk_acl 실행: 필수 점검을 확인하고 두 역할을 원자료에서 **다시** 판정한다(실행 중에 쓰인 pass 값을 믿지 않는다)."""
    why = acl_checks_problem(run)
    if why:
        return why
    verdicts = {role: role_from_files(run, role) for role in ROLES}
    bad = {role: v['problems'][:3] for role, v in verdicts.items() if not v['pass']}
    if bad:
        return 'acl role verdict failed: %s' % bad
    attempts = {v['attempt'] for v in verdicts.values()}
    if len(attempts) != 1 or not next(iter(attempts)).startswith(Path(run).name + ':'):
        return 'acl roles are not from one attempt of this run: %s' % sorted(attempts)
    started = [(_read_json(Path(run) / ('acl_%s.json.exit.json' % role)) or {}).get('started') for role in ROLES]
    if not all(type(s) in (int, float) for s in started):
        return 'attempt start time missing'
    return delivery_problem(run, min(started))


def identity_problem(ingest_log, kind):
    """수신부 기록의 신원이 **의도한 잘못된 신원 하나**인가. 기록이 없거나 다른 신원이 섞이면 근거가 아니다."""
    found = sorted(set(ENCLAVE.findall(ingest_log)))
    if found == [INTENDED_IDENTITY[kind]]:
        return None
    return 'no unambiguous record that the ingest used the wrong identity: %s' % found


def ingest_exit_problem(net_log):
    """닫혀야 할 구성에서 수신부가 **스스로 오류 종료**했는가. 신호·0·기록 없음은 거부의 근거가 아니다."""
    codes = [int(rc) for who, rc in PAIR_EXIT.findall(net_log) if who == 'ingest']
    if len(codes) != 1:
        return 'launcher record of the ingest exit code missing or ambiguous: %s' % codes
    what = classify_exit(codes[0])
    return None if what.startswith('EXIT_ERROR') else 'ingest ended by %s, not by a refusal' % what


def positive_control_problem(run, kind):
    """닫힘 실행(closed_denied)의 양성 대조: 같은 접두사의 '-acl' 실행에서 **같은 정책·거버넌스**로 허용 통신이 실제로 됐고,
    이 실행의 수신부에 의도한 잘못된 신원이 실제로 적용됐는가."""
    run = Path(run)
    suffix = '-ingest_as_central'
    if not run.name.endswith(suffix):
        return 'positive control: cannot name the paired run for %s' % run.name
    pos = run.parent / (run.name[:-len(suffix)] + '-acl')
    if _read_json(pos / 'result.json') is None:
        return 'positive control run missing: %s' % pos.name
    if (_read_json(pos / 'raw_evidence.json') or {}).get('status') != 'OK' or evidence_rules.run_scenario(pos) != 'clk_acl':
        return 'positive control: raw evidence or scenario of %s not accepted' % pos.name
    bad = acl_run_problem(pos) or crash_problem(pos, 'check')
    if bad:
        return 'positive control: %s' % bad
    for name in ('policy_link.xml', 'governance_link.xml'):
        a, b = run / name, pos / name
        if not a.is_file() or not b.is_file() or evidence_rules.file_sha(a) != evidence_rules.file_sha(b):
            return 'positive control: %s differs or is missing' % name
    return identity_problem(_read_text(run / 'ingest.log') or '', kind)
