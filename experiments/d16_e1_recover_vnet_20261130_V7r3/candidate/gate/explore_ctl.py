"""탐색기 감독 프로세스(explore_supervisor.py)와 목표 게이트가 주고받는 제어 파일의 형식과 읽기·쓰기(ROS 없음).

왜 파일인가: 감독 프로세스는 ROS 참가자가 아니다(탐색기를 죽였다 살리는 일만 한다). 같은 계정만 들어갈 수 있는 폴더(0700)의
      작은 JSON 파일 두 개면 충분하고, 새 DDS 참가자·토픽·권한을 늘리지 않는다.
  status.json  (감독 → 게이트) : {instance, state, pid, restarts, last_seq, last_reject, t_mono}
  request.json (게이트 → 감독) : {instance, seq, nonce}
요청의 진위: 폴더 권한(본인 소유·0700)이 1차 방어다. 그 위에 (1) instance — 감독 프로세스가 시작할 때 만든 난수. 다른 실행의 요청은
      거부된다. (2) seq — 정확히 last_seq+1만 받는다. 같은 요청을 다시 쓰거나 건너뛴 번호는 거부된다.
쓰기는 임시 파일 + os.replace(원자적 교체)라 반쯤 쓴 파일이 읽히지 않는다.
단위: t_mono [s](CLOCK_MONOTONIC, 같은 호스트의 두 프로세스가 같은 시계를 본다).
"""
from __future__ import annotations

import json
import os
import stat
import time
from typing import Any, Dict, Optional

STATUS, REQUEST = 'status.json', 'request.json'
STATUS_MAX_AGE_S = 2.0            # 감독 프로세스는 0.5 s마다 상태를 다시 쓴다. 이보다 오래된 상태는 '감독 프로세스가 멈췄다'로 본다
RUNNING, RESTARTING = 'RUNNING', 'RESTARTING'


def dir_problem(path: str) -> Optional[str]:
    """제어 폴더가 안전한가: 실제 폴더(링크 아님)·본인 소유·그룹/타인 권한 없음."""
    try:
        st = os.lstat(path)
    except OSError:
        return 'CTL_DIR_MISSING'
    if not stat.S_ISDIR(st.st_mode) or st.st_uid != os.getuid() or st.st_mode & 0o077:
        return 'CTL_DIR_UNSAFE'
    return None


def write_json(path: str, d: Dict[str, Any]) -> None:
    tmp = '%s.tmp.%d' % (path, os.getpid())
    with open(tmp, 'w') as f:
        json.dump(d, f)
    os.replace(tmp, path)


def read_json(path: str) -> Optional[Dict[str, Any]]:
    try:
        with open(path) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    return d if isinstance(d, dict) else None


def read_status(ctl_dir: str, now_mono: Optional[float] = None) -> Optional[Dict[str, Any]]:
    """신선한 상태만 돌려준다. 폴더가 안전하지 않거나, 파일이 없거나, 오래됐거나, 형식이 다르면 None(= 감독 프로세스를 믿을 수 없다)."""
    if dir_problem(ctl_dir) is not None:
        return None
    d = read_json(os.path.join(ctl_dir, STATUS))
    now = time.monotonic() if now_mono is None else now_mono
    if d is None or type(d.get('t_mono')) not in (int, float) or not 0 <= now - d['t_mono'] <= STATUS_MAX_AGE_S:
        return None
    if not isinstance(d.get('instance'), str) or type(d.get('restarts')) is not int or type(d.get('last_seq')) is not int:
        return None
    return d


def request_restart(ctl_dir: str, status: Dict[str, Any], nonce: str) -> int:
    """방금 읽은 상태를 기준으로 재시작 요청을 쓴다. 돌려주는 값은 요청 순번(= 감독 프로세스가 수락하면 last_seq가 될 값)."""
    seq = status['last_seq'] + 1
    write_json(os.path.join(ctl_dir, REQUEST), {'instance': status['instance'], 'seq': seq, 'nonce': str(nonce)[:32]})
    return seq


def restarted(before: Dict[str, Any], after: Optional[Dict[str, Any]], seq: int) -> bool:
    """요청한 재시작이 끝났는가: 같은 감독 실행 · 요청 순번 반영 · 재시작 횟수 +1 · **탐색기 PID가 바뀜** · 실행 중."""
    return (after is not None and after.get('instance') == before.get('instance') and after.get('last_seq') == seq
            and after.get('restarts') == before.get('restarts', 0) + 1 and after.get('state') == RUNNING
            and type(after.get('pid')) is int and after['pid'] != before.get('pid'))
