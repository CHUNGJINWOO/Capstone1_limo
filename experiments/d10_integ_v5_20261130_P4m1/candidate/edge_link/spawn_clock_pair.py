#!/usr/bin/env python3
"""4C 실행기: 시계 증거 수신부(clock_ingest, C++)와 central_net을 **한 쌍으로** 띄우고 둘 사이의 전용 통로를 만든다.

데이터 흐름: AF_UNIX/SOCK_STREAM socketpair 하나. 한쪽 끝은 수신부(쓰기, --fd=N — 수신부 구현의 인자 형식), 다른 쪽은 central_net(읽기,
  --clock-frame-fd N)에만 상속한다. 수신부는 `--fd=N` 다음에 `--clock-qos=…` 하나를 받는다(--ingest-arg로 넘긴다). 실행기는 두 자식을 만든 직후 양 끝을 닫는다. 파일 경로·추상 이름·listen·재접속이 없다.
왜: 내부 프레임에는 따로 서명하지 않으므로, 통로의 보유자가 이 둘뿐이라는 것이 신뢰 경계다. 이 조건이 깨지는 변경(경로 소켓,
  제3의 보유자, 기술자 전달, 재접속)은 서명 생략 승인의 범위 밖이다.
안전 제약
  - 시작 전에 DDS 판본·단조 시계를 확인한다. 통과하지 못하면 **아무것도 띄우지 않는다**(종료 78).
  - 한쪽이 끝나면 다른 쪽도 끝낸다. 제자리 재시작은 없다. 다시 시작하려면 이 실행기를 새로 실행해야 하며, 그때는 새 socketpair·
    새 Central 세션·새 결속이고 이전 승인은 이어지지 않는다.
  - 수신부가 먼저 끝나면 central_net이 스스로 EOF를 보고 래치·알림을 하도록 grace 시간을 준 뒤 끝낸다. 이 시간은 안전 시한이 아니라
    뒤처리 대기다(막힘은 central_net의 래치와 central_local의 만료 감시가 따로 닫는다).
  - 실행기가 죽으면 커널이 자식에게 SIGKILL을 보낸다(PR_SET_PDEATHSIG). 감시자 없는 쌍이 남지 않는다.
시계: 두 자식은 이 프로세스의 이름공간(시간 이름공간 포함)을 물려받아 같은 CLOCK_MONOTONIC을 쓴다.
사용: spawn_clock_pair.py --ingest <실행 파일> [--ingest-arg A]... [--ingest-env K=V]... [--wrap <실행 앞 명령>]
        [--ingest-log F] --net-pid-file F --ingest-pid-file F [--grace-s 0.5] -- <central_net 명령...>
단위: 시간 [s].
"""
from __future__ import annotations

import argparse
import ctypes
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import clock_runtime_check                                  # noqa: E402

EXIT_REFUSED = 78
EXIT_INGEST_ENDED = 70                                       # 수신부가 먼저 끝났다(정상 종료 요청이 없었는데)
PR_SET_PDEATHSIG = 1
POLL_S = 0.02


def log(message: str):
    print('clock_pair: %s t_wall=%.4f t_mono=%.4f' % (message, time.time(), time.monotonic()), flush=True)


def die_with_parent(parent_pid: int):
    """자식에서 exec 전에 실행할 함수를 만든다: 실행기가 사라지면 SIGKILL을 받는다.

    설정 **직후 부모 PID를 확인한다.** prctl 신호는 설정한 뒤의 부모 종료에만 오므로, fork와 prctl 사이에 실행기가 죽었으면
    신호 없이 고아 자식이 남는다. 부모가 다르면 자식을 시작하지 않는다. 설정 실패도 같다.
    """
    libc = ctypes.CDLL(None, use_errno=True)

    def apply():
        if libc.prctl(PR_SET_PDEATHSIG, int(signal.SIGKILL), 0, 0, 0) != 0:
            raise OSError(ctypes.get_errno(), 'prctl')
        if os.getppid() != parent_pid:
            raise OSError(3, 'parent exited before PR_SET_PDEATHSIG')
    return apply


def write_pid(path: str, pid: int):
    """읽는 쪽이 반쪽 파일을 보지 않게 임시 이름에 쓰고 바꾼다."""
    tmp = '%s.tmp' % path
    with open(tmp, 'w') as f:
        f.write('%d\n' % pid)
    os.replace(tmp, path)


def stop(proc: subprocess.Popen, name: str, int_wait_s: float):
    """SIGINT로 정리 기회를 주고, 남으면 SIGKILL."""
    if proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=int_wait_s)
    except subprocess.TimeoutExpired:
        log('%s did not exit after SIGINT, killing' % name)
        proc.kill()
        proc.wait(timeout=5)


def parse(argv):
    if '--' not in argv:
        raise ValueError('MISSING_NET_COMMAND')
    cut = argv.index('--')
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ingest', required=True)
    ap.add_argument('--ingest-arg', action='append', default=[])
    ap.add_argument('--ingest-env', action='append', default=[], help='수신부에만 더하는 환경변수(예: SROS2 enclave)')
    ap.add_argument('--ingest-log', default='')
    ap.add_argument('--wrap', default='', help='두 자식 명령 앞에 붙일 실행 파일(예: secure_exec.sh)')
    ap.add_argument('--net-pid-file', required=True)
    ap.add_argument('--ingest-pid-file', required=True)
    ap.add_argument('--grace-s', type=float, default=0.5)
    a = ap.parse_args(argv[:cut])
    net = argv[cut + 1:]
    if not net:
        raise ValueError('MISSING_NET_COMMAND')
    if not 0.0 <= a.grace_s <= 2.0:
        raise ValueError('GRACE_OUT_OF_RANGE')
    if any('=' not in item or item.startswith('=') for item in a.ingest_env):
        raise ValueError('BAD_INGEST_ENV')
    return a, net


def run(argv, check=clock_runtime_check.install_problem, env=None) -> int:
    """check·env는 단위 시험이 바꾼다. 명령줄에는 판본 확인을 끄는 선택지가 없다."""
    a, net_cmd = parse(argv)
    env = dict(os.environ if env is None else env)
    ingest_env = {**env, **dict(item.split('=', 1) for item in a.ingest_env)}
    for who, e in (('net', env), ('ingest', ingest_env)):
        why = check(e)
        if why is not None:
            log('REFUSED %s %s' % (who, why))
            return EXIT_REFUSED
    if not (os.path.isfile(a.ingest) and os.access(a.ingest, os.X_OK)):
        log('REFUSED CLOCK_INGEST_MISSING')
        return EXIT_REFUSED
    wrap = [a.wrap] if a.wrap else []
    ingest_end, net_end = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)    # 파이썬은 기본이 close-on-exec
    procs, log_file = {}, None
    stop_requested = []
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, lambda s, _f: stop_requested.append(s))
        log_file = open(a.ingest_log, 'ab') if a.ingest_log else None
        procs['ingest'] = subprocess.Popen(
            wrap + [a.ingest, '--fd=%d' % ingest_end.fileno()] + a.ingest_arg, env=ingest_env,
            pass_fds=(ingest_end.fileno(),), preexec_fn=die_with_parent(os.getpid()), stdout=log_file,
            stderr=subprocess.STDOUT if log_file else None)
        procs['net'] = subprocess.Popen(
            wrap + net_cmd + ['--clock-frame-fd', str(net_end.fileno())], env=env, pass_fds=(net_end.fileno(),),
            preexec_fn=die_with_parent(os.getpid()))
    except (OSError, subprocess.SubprocessError) as exc:
        log('REFUSED SPAWN_FAILED %s' % type(exc).__name__)
        for name, proc in procs.items():
            stop(proc, name, 1.0)
        return EXIT_REFUSED
    finally:
        ingest_end.close()                                   # 실행기는 통로를 갖지 않는다(그래야 한쪽 종료가 EOF가 된다)
        net_end.close()
        if log_file is not None:
            log_file.close()
    write_pid(a.net_pid_file, procs['net'].pid)
    write_pid(a.ingest_pid_file, procs['ingest'].pid)
    log('started net=%d ingest=%d' % (procs['net'].pid, procs['ingest'].pid))
    while True:
        net_rc, ingest_rc = procs['net'].poll(), procs['ingest'].poll()
        if stop_requested:                                   # 상위의 정상 종료 요청
            log('stop requested signal=%d' % stop_requested[0])
            stop(procs['net'], 'net', 2.0)
            stop(procs['ingest'], 'ingest', 1.0)
            return 0 if procs['net'].returncode in (0, -signal.SIGINT) else 1
        if net_rc is not None:
            log('net exited rc=%d, stopping ingest' % net_rc)
            stop(procs['ingest'], 'ingest', 1.0)
            return net_rc if net_rc >= 0 else 128 - net_rc
        if ingest_rc is not None:
            log('ingest exited rc=%d, closing central_net after %.2f s' % (ingest_rc, a.grace_s))
            try:
                procs['net'].wait(timeout=a.grace_s)
            except subprocess.TimeoutExpired:
                pass
            stop(procs['net'], 'net', 1.0)
            return EXIT_INGEST_ENDED
        time.sleep(POLL_S)


if __name__ == '__main__':
    try:
        sys.exit(run(sys.argv[1:]))
    except ValueError as exc:
        print('clock_pair: REFUSED %s' % exc, file=sys.stderr)
        sys.exit(EXIT_REFUSED)
