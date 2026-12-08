"""증거 명령 정책 검사 (Policy Engine의 최소 구현).

이것은 보안 경계가 아니라 가드레일(guard rail)이다. 하네스는 호출한 사용자 권한으로 실행되고, 에이전트는 하네스 밖에서
무엇이든 실행할 수 있다. 실제로 강제되는 경계는 OS 파일 권한, sudo 비밀번호, Git 호스팅 브랜치 보호, 각 에이전트 제품의
권한 프롬프트, 실차의 물리적 차단이다.

규칙
  * 셸 없이 argv 목록으로만 실행 → 파이프·리다이렉션·`;` 연결이 불가능하다.
  * DENY: 권한 상승(sudo), 원격 접속·복사(ssh/scp/rsync), 패키지 관리자, 네트워크·시스템 설정, 프로세스 종료, 파괴적 파일 조작,
    Git 쓰기 명령, bash -c / python -c 같은 검토 불가능한 인라인 코드.
  * NEEDS_APPROVAL: 실제 모터를 움직이거나 현장 스택(18190, 실차 배포)에 닿을 수 있는 명령. 작업에 사용자 승인이 기록돼 있을 때만
    실행하며, 그 기록도 "사용자가 정말 말했는지"를 하네스가 확인할 수는 없다(사람의 책임으로 남는다).
"""
from __future__ import annotations

import os
import re
from typing import Any, Dict, List, Sequence

DENY_EXECUTABLES = {
    "sudo", "su", "doas", "pkexec", "ssh", "scp", "sftp", "rsync", "rm", "shred", "dd", "mkfs", "mount",
    "umount", "kill", "pkill", "killall", "systemctl", "service", "reboot", "shutdown", "poweroff",
    "apt", "apt-get", "dpkg", "snap", "pip", "pip3", "npm", "ip", "tc", "iptables", "nft", "ethtool",
    "nmcli", "iw", "modprobe", "insmod", "rmmod", "sysctl", "tailscale", "chmod", "chown", "crontab",
    "bpftool", "curl", "wget", "bash", "sh", "zsh", "env",
}
GIT_WRITE = {"commit", "push", "pull", "merge", "rebase", "reset", "clean", "stash", "checkout", "switch",
             "worktree", "branch", "tag", "am", "apply", "cherry-pick", "revert", "restore", "rm", "mv", "gc", "prune"}
MOTOR_MARKERS = ("allow_motor_drive:=true", "--drive", "real_web_mapping_allow_motor:=true")
FIELD_MARKERS = ("18190", "limo_package_deploy")
# 로봇 계정명은 공개 저장소에 적지 않는다. 대신 모든 user@host 형태의 원격 대상을 승인 대상으로 본다.
REMOTE_TARGET = re.compile(r"(?<![\w.%+-])[A-Za-z_][\w-]*@[A-Za-z0-9<]")


def check_command(argv: Sequence[str], approvals: List[Dict[str, Any]]) -> Dict[str, Any]:
    if not argv:
        return {"decision": "DENY", "reason": "empty command"}
    exe = os.path.basename(argv[0])
    approved = {a.get("action") for a in approvals or []}
    if exe in DENY_EXECUTABLES:
        return {"decision": "DENY", "reason": f"executable '{exe}' is not allowed as harness evidence command"}
    # git은 전역 옵션(-C 경로, -c 키=값) 뒤에 하위 명령이 온다. 옵션 값을 하위 명령으로 오인하면
    # "git -C . commit"이 통과하는 버그가 생긴다(시험으로 발견해 수정).
    if exe == "git":
        sub, skip = "", False
        for a in argv[1:]:
            if skip:
                skip = False
                continue
            if a in ("-C", "-c", "--git-dir", "--work-tree", "--namespace", "--exec-path"):
                skip = True  # option that takes a value
                continue
            if a.startswith("-"):
                continue
            sub = a
            break
        if sub in GIT_WRITE:
            return {"decision": "DENY", "reason": f"git {sub} changes repository state"}
    if exe.startswith("python") and len(argv) > 2 and argv[1] == "-c":
        return {"decision": "DENY", "reason": "inline python code is not reviewable evidence; commit a script"}
    joined = " ".join(argv)
    if any(m in joined for m in MOTOR_MARKERS):
        if "real_limo_connect_or_motor" not in approved:
            return {"decision": "NEEDS_APPROVAL", "action": "real_limo_connect_or_motor",
                    "reason": "command can enable real motor drive"}
    if any(m in joined for m in FIELD_MARKERS) or REMOTE_TARGET.search(joined):
        if not ({"prod_server_18190", "real_robot_deploy"} & approved):
            return {"decision": "NEEDS_APPROVAL", "action": "prod_server_18190|real_robot_deploy",
                    "reason": "command references the field server / robot deployment"}
    return {"decision": "ALLOW", "reason": ""}
