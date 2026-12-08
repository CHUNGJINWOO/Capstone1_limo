"""`harness start`: 세션 시작 시 한 번 호출 — 식별 → 세션 연결(중복 감지) → 내 작업·인계 대기 작업 조회 → 맥락 요약.

에이전트별 연결 방법
  * Claude Code: SessionStart hook(설정 파일의 hooks)이 이 명령을 실행하고 출력 텍스트를 첫 맥락으로 받게 할 수 있다.
    설정 변경이므로 사용자 승인 후 적용한다(docs/design/distributed/AGENT_QUICKSTART.md의 예시).
  * Codex / Antigravity: hook 지원 범위를 이 PC에서 확인하지 못했다 → AGENTS.md 지침 또는 wrapper(`agent_env.sh`)로
    작업 시작 시 이 명령을 직접 실행한다.
세션 규칙
  * 같은 외부 세션(채팅)에서 다시 부르면 기존 하네스 세션을 재사용(heartbeat만 갱신).
  * 같은 Agent ID로 **다른** 외부 세션이 최근(10분 이내) heartbeat 중이면 DUPLICATE_SESSION으로 멈춘다(두 창이 같은 ID를 쓰는 사고 방지).
    정말 이전 창이 끝났다면 `--force-new-session`으로 새 세션을 만들고, 이전 세션은 superseded로 끝나며 작업 lease는 인계 절차를 따른다.
"""
from __future__ import annotations

import datetime as _dt
from pathlib import Path
from typing import Any, Dict, List

from .agents import DETECT_OFFLINE_AFTER_S, AgentError, AgentRegistry
from .identity import resolve
from .state import TERMINAL_STATES, Registry


def start(reg: Registry, repo: Path, force_new_session: bool = False, env=None) -> Dict[str, Any]:
    ident = resolve(reg.root, repo, env)
    if ident["status"] != "IDENTIFIED":
        return {"status": ident["status"], "identity": ident,
                "message": "Agent ID를 결정할 수 없어 추측하지 않습니다. " + ident.get("fix", "")}
    ar = AgentRegistry(reg.root)
    aid = ident["agent_id"]
    try:
        acq = ar.acquire_session(
            aid,
            model=None if ident["model"] == "UNKNOWN" else ident["model"],
            effort=None if ident["effort"] == "UNKNOWN" else ident["effort"],
            source="auto",
            external_key=ident["external_session_key"],
            worktree=ident["worktree"],
            branch=ident["branch"] or "",
            force_new_session=force_new_session,
        )
    except AgentError:
        return {"status": "UNREGISTERED", "identity": ident,
                "message": f"{aid} is not in the Agent Registry: harness agent register {aid} --name ... --provider ... --client ..."}
    if acq["status"] == "DUPLICATE_SESSION":
        cur = acq["active_session"]
        age = acq["heartbeat_age_s"]
        return {"status": "DUPLICATE_SESSION", "identity": ident, "active_session": cur, "heartbeat_age_s": age,
                "message": f"{aid} already has an active session ({cur}, heartbeat {age:.0f}s ago) from another client "
                           "session. If that window is closed, rerun with --force-new-session."}
    session, action = acq["session"], acq["action"]
    sid = session["session_id"]
    mine: List[Dict[str, Any]] = []
    available: List[Dict[str, Any]] = []
    for t in reg.list():
        if t["state"] in TERMINAL_STATES:
            continue
        row = {"task_id": t["task_id"], "state": t["state"], "owner": t.get("owner"), "lease_active": reg.lease_active(t),
               "owner_session": t.get("owner_session"), "verification": (t.get("last_verification") or {}).get("overall"),
               "handoff": str(reg.task_dir(t["task_id"]) / "handoff.md") if (reg.task_dir(t["task_id"]) / "handoff.md").exists() else None}
        if t.get("owner") == aid:
            row["needs_takeover_for_this_session"] = bool(t.get("owner_session")) and t.get("owner_session") != sid
            mine.append(row)
        elif not row["lease_active"]:
            available.append(row)
    lines = [f"# Harness session — {aid} ({action})",
             f"- session: {sid} · client: {ident['client']} · identified by: {ident['source']}",
             f"- worktree: {ident['worktree']} · branch: {ident['branch']} · effort: {ident['effort']} · model: {session.get('model')}",
             "- rules: AGENTS.md + docs/design/distributed/AGENT_QUICKSTART.md (no commit/push/PR, deletion, system change, real-robot motion or deploy without user approval; report verification levels honestly)",
             "## My tasks"] + [f"- {r['task_id']} [{r['state']}] verify={r['verification']}" + (
                 f" — previous session owns the lease: `harness task takeover {r['task_id']} --agent {aid} --session {sid} --reason ...`"
                 if r.get("needs_takeover_for_this_session") else "") for r in mine] + (["- (none)"] if not mine else []) + \
        ["## Tasks available to take over (lease expired / released)"] + \
        [f"- {r['task_id']} owner={r['owner']} [{r['state']}] handoff={r['handoff']}" for r in available] + (["- (none)"] if not available else [])
    return {"status": "OK", "agent_id": aid, "session_id": sid, "action": action, "identity": ident,
            "my_tasks": mine, "available_tasks": available, "text": "\n".join(lines)}
