"""Agent ID 자동 식별 (Harness M2): 새 채팅·세션마다 사용자가 "나는 claude-01"이라고 말하지 않아도 되게 한다.

식별 순서 (앞에서 결정되면 멈춘다. 추측하지 않는다)
  1. 환경 변수 HARNESS_AGENT_ID  — 실행 wrapper(`agent_env.sh`)나 에이전트 설정(Claude Code settings의 env)이 넣어 준다.
  2. 공유 상태의 바인딩 규칙 <state>/identity/bindings.json — (client, worktree 절대경로[, instance]) → agent_id.
     사용자가 에이전트마다 최초 1회 `harness identity bind --agent-id X` 로 만든다.
     같은 PC의 두 Claude 인스턴스는 보통 서로 다른 worktree를 쓰므로 worktree로 구분된다. 같은 worktree를 같이 쓰면
     규칙이 2개 걸려 모호해지므로 → 자동 선택하지 않고 HARNESS_AGENT_ID(또는 HARNESS_INSTANCE) 설정을 요구한다.
  3. 결정 불가 → status="UNIDENTIFIED", 초기 설정 방법을 안내한다.

클라이언트 감지 (환경 변수 **이름 allowlist만** 읽는다)
  Claude Code: CLAUDECODE=1, CLAUDE_CODE_SESSION_ID(외부 세션 ID), CLAUDE_EFFORT(추론 강도).
  Codex·Antigravity: 이 PC에서 고유 환경 변수를 확인하지 못했다 → HARNESS_CLIENT로 지정하거나 wrapper 사용.
  같은 환경에 있는 토큰류(CLAUDE_CODE_MESSAGING_TOKEN, 계정 UUID, 이메일 등)는 **읽지도 저장하지도 않는다.**
  외부 세션 ID는 인증 수단이 아니지만, 그대로 저장하지 않고 SHA-256 앞 16자리만 저장해 "같은 세션인지" 비교에만 쓴다.

주의: Agent ID는 협업용 꼬리표이지 보안 인증이 아니다(누구나 환경 변수를 바꿀 수 있다).
"""
from __future__ import annotations

import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

from .common import atomic_write_json, git_branch, now_iso

ENV_ALLOWLIST = ("HARNESS_AGENT_ID", "HARNESS_INSTANCE", "HARNESS_CLIENT", "HARNESS_MODEL",
                 "CLAUDECODE", "CLAUDE_CODE_SESSION_ID", "CLAUDE_EFFORT")


def safe_env(env: Optional[Dict[str, str]] = None) -> Dict[str, str]:
    """허용 목록에 있는 변수만 꺼낸다(나머지는 보지도 않는다)."""
    env = os.environ if env is None else env
    return {k: env[k] for k in ENV_ALLOWLIST if k in env}


def detect_client(e: Dict[str, str]) -> str:
    if e.get("HARNESS_CLIENT"):
        return e["HARNESS_CLIENT"].lower()
    if e.get("CLAUDECODE") == "1":
        return "claude-code"
    return "unknown"


def external_session_key(e: Dict[str, str]) -> Optional[str]:
    raw = e.get("CLAUDE_CODE_SESSION_ID")
    return hashlib.sha256(raw.encode()).hexdigest()[:16] if raw else None


class IdentityStore:
    """worktree·client → agent_id 바인딩 저장소.
    왜 잠금이 필요한가: 두 에이전트가 동시에 bind/unbind를 실행하면 서로 같은 bindings.json을 읽고
    각자 덮어써 한쪽 바인딩이 사라지는 lost update가 발생한다(M1.3 결함 수정).
    데이터 흐름: .bindings.lock(flock) 획득 → 파일 읽기 → 충돌 검사/갱신 → 원자적 교체 → 잠금 해제.
    한계: 협조적 파일 잠금이므로 하네스 외부의 직접 파일 수정은 막지 못한다."""

    def __init__(self, state_dir: Path):
        self.path = Path(state_dir) / "identity" / "bindings.json"
        self.lock_path = self.path.parent / ".bindings.lock"

    @contextlib.contextmanager
    def _lock(self) -> Iterator[None]:
        self.lock_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.lock_path, "a+") as fh:
            fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(fh.fileno(), fcntl.LOCK_UN)

    def _load_locked(self) -> List[Dict[str, Any]]:
        return json.loads(self.path.read_text()).get("bindings", []) if self.path.exists() else []

    def load(self) -> List[Dict[str, Any]]:
        return self._load_locked()

    def bind(self, agent_id: str, client: str, worktree: str, instance: str = "") -> Dict[str, Any]:
        rule = {"agent_id": agent_id, "client": client, "worktree": str(Path(worktree).resolve()), "instance": instance,
                "created_at": now_iso()}
        with self._lock():
            rules = self._load_locked()
            for r in rules:
                same_key = (r["client"], r["worktree"], r.get("instance", "")) == (rule["client"], rule["worktree"], instance)
                if same_key and r["agent_id"] != agent_id:
                    raise ValueError(f"binding already maps this client/worktree/instance to {r['agent_id']}; unbind first")
            rules = [r for r in rules if (r["client"], r["worktree"], r.get("instance", "")) != (rule["client"], rule["worktree"], instance)]
            rules.append(rule)
            atomic_write_json(self.path, {"bindings": rules})
            return rule

    def unbind(self, agent_id: str, worktree: str) -> int:
        resolved = str(Path(worktree).resolve())
        with self._lock():
            rules = self._load_locked()
            keep = [r for r in rules if not (r["agent_id"] == agent_id and r["worktree"] == resolved)]
            atomic_write_json(self.path, {"bindings": keep})
            return len(rules) - len(keep)


def resolve(state_dir: Path, repo: Path, env: Optional[Dict[str, str]] = None) -> Dict[str, Any]:
    """현재 실행 환경의 Agent ID를 결정한다. 결정 근거(source)와 모호성을 함께 돌려준다."""
    e = safe_env(env)
    client = detect_client(e)
    wt = str(Path(repo).resolve())
    out = {"client": client, "worktree": wt, "branch": git_branch(Path(repo)), "effort": e.get("CLAUDE_EFFORT", "UNKNOWN"),
           "model": e.get("HARNESS_MODEL", "UNKNOWN"), "external_session_key": external_session_key(e),
           "instance": e.get("HARNESS_INSTANCE", "")}
    if e.get("HARNESS_AGENT_ID"):
        return {**out, "status": "IDENTIFIED", "agent_id": e["HARNESS_AGENT_ID"], "source": "env:HARNESS_AGENT_ID"}
    rules = [r for r in IdentityStore(state_dir).load() if r["worktree"] == wt and r["client"] == client]
    if out["instance"]:
        rules = [r for r in rules if r.get("instance", "") == out["instance"]]
    if len(rules) == 1:
        return {**out, "status": "IDENTIFIED", "agent_id": rules[0]["agent_id"], "source": "binding:worktree+client"}
    if len(rules) > 1:
        return {**out, "status": "AMBIGUOUS", "agent_id": None, "candidates": [r["agent_id"] for r in rules],
                "source": "binding", "fix": "set HARNESS_AGENT_ID (or HARNESS_INSTANCE) for this instance"}
    return {**out, "status": "UNIDENTIFIED", "agent_id": None, "source": None,
            "fix": f"run once: harness identity bind --agent-id <claude-01|claude-02|codex-01|antigravity-01> (client={client})"}
