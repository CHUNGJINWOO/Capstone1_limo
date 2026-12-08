#!/usr/bin/env python3
"""Frontier 탐색기 감독 프로세스 — 탐색기를 자식으로 띄우고, 목표 게이트의 요청이 있을 때만 **같은 인자로 다시 띄운다**(ROS 없음).

왜 필요한가: 시계 래치의 운영자 복구(R)에서는 재사용될 수 있는 상태를 전부 버려야 한다. 탐색기(explore_lite·P1)는 도달 실패한
      frontier 목록(blacklist)·이전 목표·진행 기록을 프로세스 안에 갖고 있고 지우는 인터페이스가 없다 → 프로세스를 다시 띄우는 수밖에 없다.
      그런데 탐색기는 launch 수명 정책에서 '주행 묶음'이라, 탐색기 프로세스가 끝나면 목표 게이트·Nav2까지 함께 내려간다.
      그래서 launch에는 이 감독 프로세스가 보이게 하고, 탐색기는 그 자식으로 둔다.
수명 정책은 그대로다(fail-closed)
  * 명령줄에 탐색기 실행 파일 이름이 남아 있어 lifecycle_policy.classify()가 이 프로세스를 'drive'로 분류한다.
  * 이 프로세스가 끝나면(종료 신호·오류) 자식도 끝낸다. 강제 종료(SIGKILL)되면 커널이 자식에게 SIGKILL을 보낸다(PR_SET_PDEATHSIG).
  * **재시작 중이 아닐 때** 자식이 죽으면 이 프로세스도 끝난다 → launch가 주행 묶음을 닫는다(지금의 '탐색기 종료'와 같은 결과).
  * 재시작에 실패하면(실행 파일 해시 불일치, 자식이 끝나지 않음, 다시 뜨지 않음) 이 프로세스가 끝난다 → 주행 묶음 닫힘.
P1 탐색기: launch는 실행 파일의 SHA-256을 처음 한 번만 확인한다. 여기서는 **띄울 때마다** 다시 확인한다(--exe·--sha256).
이 프로세스가 하지 않는 일: 목표·속도·권한을 만들지 않는다. 탐색기가 다시 떠도 목표 게이트가 맵핑 RUNNING(= 유효한 arm + 운영자 요청)
      이 아니면 그 목표를 Nav2에 전달하지 않는다. 재시작 요청의 판단(언제 다시 띄울지)은 게이트가 한다.
종료 코드: 자식의 종료 코드(예기치 않은 종료) · 70 자식이 끝나지 않음 · 71 실행 파일 확인 실패 · 72 제어 폴더 문제 · 73 다시 뜨지 않음.
단위: 시간 [s].
"""
import argparse
import ctypes
import hashlib
import os
import secrets
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import explore_ctl as ctl   # noqa: E402

PR_SET_PDEATHSIG = 1


def child_setup():
    """자식(탐색기)이 exec되기 직전에 실행된다.
    1) 별도 프로세스 그룹: 감독 프로세스가 신호를 **한 번만** 전달하게 한다(그룹 신호와 전달 신호가 겹쳐 두 번 가지 않게).
    2) 부모 사망 신호: 감독 프로세스가 어떤 식으로든 죽으면 커널이 자식에게 SIGKILL을 보낸다(탐색기만 남는 일이 없게)."""
    os.setpgrp()
    ctypes.CDLL(None, use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGKILL)


def sha256_of(path: str) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


class Supervisor:
    def __init__(self, a, cmd):
        self.a, self.cmd = a, cmd
        self.instance = secrets.token_hex(8)      # 이 감독 실행의 식별자. 다른 실행에 쓴 요청은 받지 않는다
        self.child = None
        self.restarts = 0
        self.last_seq = 0
        self.last_reject = None
        self.state = ctl.RESTARTING
        self.stop = None                          # 받은 종료 신호 번호
        self.status_path = os.path.join(a.ctl_dir, ctl.STATUS)
        self.request_path = os.path.join(a.ctl_dir, ctl.REQUEST)

    def log(self, msg):
        print('explore_supervisor: ' + msg, flush=True)

    def write_status(self):
        ctl.write_json(self.status_path, {
            'instance': self.instance, 'state': self.state, 'pid': self.child.pid if self.child else None,
            'restarts': self.restarts, 'last_seq': self.last_seq, 'last_reject': self.last_reject,
            't_mono': time.monotonic(), 'supervisor_pid': os.getpid()})

    def verify_exe(self):
        """P1: 띄우기 직전에 실행 파일이 승인된 그 파일인지 다시 확인한다. 다르면 띄우지 않는다."""
        if not self.a.sha256:
            return None
        try:
            got = sha256_of(self.a.exe)
        except OSError as exc:
            return 'EXE_UNREADABLE:%s' % exc.__class__.__name__
        return None if got == self.a.sha256 else 'EXE_SHA256_MISMATCH'

    def spawn(self):
        why = self.verify_exe()
        if why is not None:
            self.log('refusing to start explorer: ' + why)
            return 71
        try:
            self.child = subprocess.Popen(self.cmd, preexec_fn=child_setup)
        except OSError as exc:
            self.log('cannot start explorer: %s' % exc)
            return 73
        self.state = ctl.RUNNING
        self.write_status()
        self.log('explorer started pid=%d restarts=%d' % (self.child.pid, self.restarts))
        return None

    def stop_child(self):
        """자식을 끝낸다: SIGINT(정상 종료 요청) → 시한 뒤 SIGKILL. 끝났으면 True."""
        c = self.child
        if c is None or c.poll() is not None:
            return True
        for sig, wait in ((signal.SIGINT, self.a.stop_timeout_s), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(c.pid, sig)             # 자식은 자기 프로세스 그룹의 리더다(child_setup)
            except ProcessLookupError:
                pass
            try:
                c.wait(timeout=wait)
                return True
            except subprocess.TimeoutExpired:
                continue
        return False

    def poll_request(self):
        """요청 파일을 읽어, 지금 실행(instance)의 **다음 순번** 요청이면 순번을 돌려준다. 그 밖은 거부하고 사유를 상태에 남긴다."""
        d = ctl.read_json(self.request_path)
        if d is None:
            return None
        seq = d.get('seq')
        if type(seq) is not int or seq <= self.last_seq:
            return None                           # 이미 처리한 요청(파일은 지우지 않는다. 순번으로 구분한다)
        why = None
        if d.get('instance') != self.instance:
            why = 'INSTANCE_MISMATCH'
        elif seq != self.last_seq + 1:
            why = 'SEQ_NOT_NEXT'
        if why is not None:
            mark = '%s:%s' % (why, seq)
            if mark != self.last_reject:
                self.last_reject = mark
                self.log('restart request rejected: ' + mark)
            return None
        return seq

    def run(self):
        why = ctl.dir_problem(self.a.ctl_dir)
        if why is not None:
            self.log(why)
            return 72
        try:
            os.unlink(self.request_path)          # 이전 실행이 남긴 요청은 이번 실행의 것이 아니다
        except OSError:
            pass
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda s, _f: setattr(self, 'stop', s))
        rc = self.spawn()
        if rc is not None:
            return rc
        next_status = 0.0
        while True:
            if self.stop is not None:             # launch의 종료 요청: 자식에게 전달하고 함께 끝난다
                self.state = 'STOPPING'
                self.write_status()
                return 0 if self.stop_child() else 70
            rc = self.child.poll()
            if rc is not None:                    # 재시작 중이 아닌데 자식이 끝났다 → 감독도 끝난다(주행 묶음 닫힘)
                self.log('explorer exited unexpectedly rc=%s' % rc)
                self.state = 'EXITED'
                self.write_status()
                return rc if rc > 0 else 1
            seq = self.poll_request()
            if seq is not None:
                self.state = ctl.RESTARTING
                self.last_seq = seq
                self.write_status()
                self.log('restart requested seq=%d (old pid=%d)' % (seq, self.child.pid))
                if not self.stop_child():
                    self.log('explorer did not stop')
                    return 70
                self.restarts += 1
                rc = self.spawn()
                if rc is not None:
                    return rc
            now = time.monotonic()
            if now >= next_status:                # 주기 갱신: 게이트가 '감독 프로세스가 살아 있다'를 상태의 나이로 안다
                next_status = now + 0.5
                self.write_status()
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ctl-dir', required=True, help='제어 파일 폴더(본인 소유·0700, 미리 만들어져 있어야 한다)')
    ap.add_argument('--exe', default='', help='해시를 확인할 실행 파일(P1)')
    ap.add_argument('--sha256', default='', help='그 파일의 승인된 SHA-256(64자리 hex). 주면 띄울 때마다 확인')
    ap.add_argument('--stop-timeout-s', type=float, default=3.0, help='SIGINT 뒤 자식 종료를 기다리는 시간. 넘으면 SIGKILL')
    ap.add_argument('cmd', nargs=argparse.REMAINDER, help='-- 뒤에 탐색기 명령')
    a = ap.parse_args()
    cmd = a.cmd[1:] if a.cmd[:1] == ['--'] else a.cmd
    if not cmd or bool(a.exe) != bool(a.sha256) or (a.sha256 and len(a.sha256) != 64):
        print('explore_supervisor: 사용법 오류 — "-- <탐색기 명령>"이 필요하고 --exe와 --sha256은 함께 준다', file=sys.stderr)
        return 2
    sup = Supervisor(a, cmd)
    try:
        return sup.run()
    finally:
        if sup.child is not None and sup.child.poll() is None:      # 어떤 경로로 끝나든 자식을 남기지 않는다
            sup.stop_child()


if __name__ == '__main__':
    sys.exit(main())
