#!/usr/bin/env python3
"""[시험 도구] 권한 확인 프로세스의 감시 실행기: 출력을 **남는 파일**에 바로 쓰고, 종료 상태(코드·신호·시간 초과)를 기록한 뒤 판정한다.

사용: acl_supervise.py <central_net|edge_clock> <결과 파일> -- <명령...>      환경(enclave)은 그대로 물려준다.
환경 D5_ACL_ATTEMPT(<실행 이름>:<16 hex>)가 필수다. 로그 첫 줄과 종료 기록에 쓰고, 로그·결과 파일의 해시를 종료 기록에 남긴다.
만드는 파일: <결과>.log(자식의 표준 출력·오류, 키 저장소 경로 가림), <결과>.exit.json(종료 상태), <결과>(판정). 이미 있으면 시작하지 않는다.
core 파일은 만들지 않는다(신원 키가 담길 수 있다). 이 실행기가 쓰지 못한 결과는 통과가 아니다. 종료 0 = 역할 판정 통과.
"""
import json
import os
import re
import resource
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import acl_verdict                                             # noqa: E402
import evidence_rules                                          # noqa: E402

TIMEOUT_S = 30.0
KEYSTORE = re.compile(r'/tmp/d5sec-[A-Za-z0-9]+')


def no_core():
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))


def supervise(role, out, command, timeout=TIMEOUT_S):
    out = Path(out)
    log_path, exit_path = Path('%s.log' % out), Path('%s.exit.json' % out)
    if out.exists() or exit_path.exists() or log_path.exists():
        print('acl_supervise: REFUSED result already exists for %s' % role, file=sys.stderr)
        return 2
    attempt = os.environ.get('D5_ACL_ATTEMPT', '')
    if not acl_verdict.ATTEMPT.fullmatch(attempt):
        print('acl_supervise: REFUSED missing or bad D5_ACL_ATTEMPT for %s' % role, file=sys.stderr)
        return 2
    with open(log_path, 'x') as log:
        log.write(acl_verdict.HEADER % (attempt, role) + '\n')
        log.flush()
        started = time.time()
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, preexec_fn=no_core)

        def pump():
            for raw in iter(child.stdout.readline, b''):
                log.write(KEYSTORE.sub('/tmp/d5sec-***', raw.decode(errors='replace')))
                log.flush()
        reader = threading.Thread(target=pump, daemon=True)
        reader.start()
        timed_out = False
        try:
            child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
            child.kill()
            child.wait(timeout=5)
        reader.join(timeout=5)
        drained = not reader.is_alive()
    probe_path = Path('%s.probe.json' % out)
    record = {'role': role, 'attempt': attempt, 'returncode': child.returncode, 'timed_out': timed_out, 'output_drained': drained,
              'log_sha256': evidence_rules.file_sha(log_path),
              'probe_sha256': evidence_rules.file_sha(probe_path) if probe_path.is_file() else None,
              'classification': acl_verdict.classify_exit(child.returncode, timed_out), 'started': started, 'ended': time.time()}
    with open(exit_path, 'x') as f:
        json.dump(record, f)
    verdict = acl_verdict.role_verdict(role, acl_verdict._read_json(probe_path), log_path.read_text(errors='replace'), record)
    tmp = Path('%s.tmp' % out)
    with open(tmp, 'x') as f:
        json.dump(verdict, f)
    os.replace(tmp, out)                                       # 시나리오는 이 파일이 생긴 뒤에 읽는다
    print(json.dumps(verdict))
    return 0 if verdict['pass'] else 1


if __name__ == '__main__':
    if len(sys.argv) < 5 or sys.argv[1] not in acl_verdict.ROLES or sys.argv[3] != '--':
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    sys.exit(supervise(sys.argv[1], sys.argv[2], sys.argv[4:]))
