"""Handoff 생성기: 다음 에이전트가 대화 기록 없이 바로 이어서 일할 수 있는 인계 문서를 만든다.

내용은 에이전트의 기억이 아니라 레지스트리·Git·증거 파일에서 계산한다(검증 판정, Postflight, 변경 파일, 승인, 미해결 문제,
다음 단계, 학습 정리). 공통 문서(HANDOFF.md 등)는 절대 직접 고치지 않고 "어느 문서를 왜 갱신해야 하는지" 제안만 붙인다
— 여러 에이전트가 같은 공통 문서를 동시에 덮어쓰는 충돌을 피하기 위함이다.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List

from .common import atomic_write_json, atomic_write_text, git_head, now_iso, path_in_prefixes, redact, sha256_text
from .evidence import Evidence, verify
from .postflight import postflight
from .state import Registry


def _doc_targets(changed: List[str], verification: Dict[str, Any]) -> Dict[str, str]:
    t = {"HANDOFF.md": "always: task outcome, open issues, next steps"}
    if any(path_in_prefixes(p, ["capstone_ws", "fleet_control", "scripts", "experiments"]) for p in changed):
        t["CODE_INDEX.md"] = "new/changed code or experiment paths"
    if verification.get("criteria"):
        t["VALIDATION.md"] = "test evidence (incl. FAILED/UNVERIFIED/BLOCKED rows)"
        t["CURRENT_STATUS.md"] = "implementation vs verification level of the area"
    return t


def generate(reg: Registry, repo: Path, task_id: str, agent: str) -> Dict[str, Any]:
    """단일 revision 기준으로 검증·Postflight·증거 목록을 계산하고 handoff.md를 원자적으로 게시한다.
    왜: 기존 구현은 verify/postflight를 별도 저장 후 out.write_text()로 직접 써서,
    중단 시 반쯤 써진 파일이나 서로 다른 revision이 섞인 인계 문서가 남을 수 있었다(M1.3 결함 수정)."""
    repo_resolved = Path(repo).resolve()
    task = reg.load(task_id)
    snap_rev = task.get("revision")
    ver = verify(reg, repo_resolved, task_id, agent, persist=False)
    post = postflight(reg, repo_resolved, task_id, agent, persist=False)
    recs = Evidence(reg, repo_resolved).records(task_id)
    changed = [c["path"] for c in post["changed"]]
    gen_at = now_iso()
    lines = [
        f"# Handoff — {task_id}",
        f"- generated: {gen_at} by {agent} (harness M1.3; content below is computed from revision {snap_rev}, git and evidence files)",
        f"- title / goal: {task.get('title')} — {task.get('goal')}",
        f"- state: **{task['state']}**, owner: {task.get('owner')}, role: {task.get('owner_role', 'implementer')}, handoff_status: generated",
        f"- branch / worktree: {task.get('branch')} / {task.get('worktree')}; base {task.get('base_commit')}; HEAD now {git_head(repo_resolved)}",
        f"- scope: {task['scope_paths']}  outputs: {task.get('output_paths') or []}",
        "",
        "## Verification (harness computed — not an agent claim)",
        f"overall: **{ver['overall']}** (a harness VERIFIED is never real-robot motion-safety approval)",
        "",
        "| criterion | verdict | level | reason | evidence |",
        "|---|---|---|---|---|",
    ]
    for c in ver["criteria"]:
        lines.append(f"| {c['criterion']} | {c['verdict']} | {c.get('level', '')} | {c.get('reason', '')} | {', '.join(c['evidence'][-3:])} |")
    lines += ["", "## Evidence records", "| id | kind | status | level | attestation | exit | artifact |", "|---|---|---|---|---|---|---|"]
    for r in recs:
        art = r["artifacts"][0]["path"] if r.get("artifacts") else ""
        lines.append(f"| {r['evidence_id']} | {r['kind']} | {r['status']} | {r['level']} | {r['attestation']} | {r.get('exit_code')} | {art} |")
    lines += ["", f"## Postflight: **{post['status']}**",
              f"- changed paths: {len(changed)}, out of scope: {post['out_of_scope']}",
              f"- pre-existing files preserved: {post['preserved_preexisting']}, damaged: {[d['path'] for d in post['damaged_preexisting']]}"]
    lines += [f"- [{f['level']}] {f['code']}: {f['message']}" for f in post["findings"][:30]]
    lines += ["", "### Changed files"] + [f"- `{c['code']}` {c['path']}" for c in post["changed"][:80]]
    lines += ["", "## Approvals", "- required: " + (", ".join(task.get("approvals_required") or []) or "none")]
    lines += [f"- recorded: {a['action']} — \"{a['user_quote']}\" ({a['recorded_at']})" for a in task.get("approvals", [])]
    ln = task.get("learning_notes") or {}
    lines += ["", "## Learning notes (학습 정리 — agent written, not verified by the harness)",
              f"- change kind: {task.get('change_kind') or 'unspecified'} (comment_only | functional | mixed)"]
    for key, title in (("implemented", "무엇을 구현했는가"), ("why", "왜"), ("techniques", "사용 기술·알고리즘 → 코드 위치"),
                       ("prerequisites", "선수 지식"), ("try_yourself", "직접 바꿔/시험해 볼 항목"), ("next_topics", "다음 학습 주제")):
        v = ln.get(key)
        if v:
            lines.append(f"- **{title}**: " + ("; ".join(v) if isinstance(v, list) else str(v)))
    if not ln:
        lines.append("- (none recorded — required for major development tasks by the comment/learning principle)")
    lines += ["", "## Open issues"] + [f"- {x}" for x in task.get("open_issues") or ["(none recorded)"]]
    lines += ["", "## Next steps"] + [f"- {x}" for x in task.get("next_steps") or ["(none recorded)"]]
    targets = _doc_targets(changed, ver)
    lines += ["", "## Common-doc update proposals (not applied)"] + [f"- {d}: {why}" for d, why in targets.items()]
    lines += ["", "## Resume", f"1. `harness task show {task_id}` and read this file",
              f"2. `harness context {task_id} --level L1`",
              f"3. if lease expired: `harness task takeover {task_id} --agent <you> --reason ...`"]
    text, _ = redact("\n".join(lines) + "\n")
    out = reg.task_dir(task_id) / "handoff.md"
    atomic_write_text(out, text)
    updates: Dict[str, Any] = {
        "handoff_status": "generated",
        "handoff_meta": {
            "generated_at": gen_at,
            "generated_by": agent,
            "source_revision": snap_rev,
            "sha256": sha256_text(text),
            "evidence_ids": [r["evidence_id"] for r in recs],
            "verification": ver["overall"],
            "postflight": post["status"],
            "repo": str(repo_resolved),
        },
    }
    if ver.get("overall") != "WORKTREE_MISMATCH":
        updates["last_verification"] = (
            {k: ver[k] for k in ("checked_at", "checked_by", "overall", "head", "scope_fingerprint", "task_revision", "repo")}
            | {"counts": {v: sum(1 for r in ver["criteria"] if r["verdict"] == v) for v in {r["verdict"] for r in ver["criteria"]}}}
        )
    if post.get("persisted", True) is not False:
        updates["last_postflight"] = {
            "checked_at": post["checked_at"], "status": post["status"], "changed": len(changed),
            "out_of_scope": len(post["out_of_scope"]), "damaged_preexisting": len(post["damaged_preexisting"]),
            "head": post["head"], "repo": str(repo_resolved),
        }
        atomic_write_json(reg.task_dir(task_id) / "postflight.json", post)
    reg.set_internal_many(task_id, agent, updates, "handoff")
    return {"path": str(out), "sha256": updates["handoff_meta"]["sha256"], "source_revision": snap_rev,
            "verification": ver["overall"], "postflight": post["status"], "doc_targets": targets}
