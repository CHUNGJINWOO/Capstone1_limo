"""작업 시작 스냅샷(snapshot)과 종료 점검(Postflight).

왜 필요한가
  이 저장소에는 여러 에이전트의 미커밋 변경과 미추적 실험 자료가 수천 개 있다. "내 작업이 남의 작업을 건드리지 않았다"는
  말만으로는 부족하므로, 시작 시 모든 dirty/untracked 파일의 내용 해시를 찍어 두고 종료 시 다시 비교해 증명한다.

snapshot  : 작업 시작 시 기존 변경 파일 목록 + 해시(64 MB 초과 파일은 크기+수정시각으로 대체 — 대용량 rosbag 해시는 너무 느림)
postflight: 1) 범위 밖 기존 파일이 바이트 단위로 그대로인지  2) 이번 작업이 바꾼 경로와 범위 밖 변경
            3) 바뀐 텍스트 파일의 비밀값 패턴  4) 공통 문서 직접 편집(변경 제안 권장)  5) 생성물(pycache, .so)
읽기 전용: 아무것도 되돌리거나 스테이징하지 않는다. BLOCKED는 "사람이 확인하라"는 신호이지 강제 차단이 아니다.
하네스 상태 디렉터리가 저장소 안에 있으면, 안전 조건(루트 아님·표식 파일 있음·Git 추적 파일 없음)을 만족할 때만 제외한다.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List

from .common import atomic_write_json, find_secrets, git_head, git_status, now_iso, path_in_prefixes, sha256_file
from .state import HarnessError, Registry

COMMON_DOCS = {"START_HERE.md", "AGENTS.md", "WORKTREES.md", "ARCHITECTURE.md", "CODE_INDEX.md", "VALIDATION.md",
               "CURRENT_STATUS.md", "HANDOFF.md", "DECISIONS.md"}
MAX_SCAN_BYTES = 2 << 20


BIG_FILE = 64 << 20  # larger files are fingerprinted by size+mtime (hashing GB rosbags per run is too slow)


def _hash_or_none(p: Path):
    if p.is_file():
        st = p.stat()
        if st.st_size > BIG_FILE:
            return f"stat:{st.st_size}:{st.st_mtime_ns}"
        return sha256_file(p)
    if p.is_dir():
        return "dir"
    return None


def _registry_prefix(reg: Registry, repo: Path):
    """하네스 자신의 상태 디렉터리가 저장소 안에 있으면(--state-dir 지정) 그 상대 경로를 돌려준다.
    제외는 위험할 수 있으므로(예: 상태 디렉터리를 저장소 루트나 소스 폴더로 잘못 지정하면 실제 변경이 전부 숨겨짐)
    다음을 모두 만족할 때만 제외한다: 루트가 아님, 하네스 표식 파일(.agent_harness_state)이 있음, Git 추적 파일이 0개."""
    from .state import STATE_MARKER
    from .common import git
    try:
        rel = str(reg.root.resolve().relative_to(repo.resolve()))
    except ValueError:
        return None
    if rel in ("", "."):
        return None
    if not (reg.root / STATE_MARKER).exists():
        return None
    rc, out = git(repo, ["ls-files", "--", rel])
    if rc != 0 or out.strip():
        return None
    return rel


def _status_without_registry(reg: Registry, repo: Path) -> Dict[str, str]:
    st = git_status(repo)
    pre = _registry_prefix(reg, repo)
    return {k: v for k, v in st.items() if not (pre and path_in_prefixes(k, [pre]))}


def _norm_wt(path_val: Any) -> Any:
    return str(Path(path_val).resolve()) if path_val else None


def take_snapshot(reg: Registry, repo: Path, task_id: str, agent: str) -> Dict[str, Any]:
    """작업 시작 시점의 dirty/untracked 파일 해시를 기록한다.
    왜 작업트리를 검사하는가: task.worktree와 다른 linked worktree에서 스냅샷을 찍으면
    실제 작업 트리의 변경을 놓치거나 다른 작업트리의 상태를 오인할 수 있다(M1.3 결함 수정)."""
    repo_resolved = Path(repo).resolve()
    task = reg.load(task_id)
    expected_wt = _norm_wt(task.get("worktree"))
    if expected_wt and expected_wt != str(repo_resolved):
        raise HarnessError(f"worktree mismatch: snapshot in {repo_resolved}, but task {task_id} is bound to {expected_wt}")
    st = _status_without_registry(reg, repo_resolved)
    snap = {"task_id": task_id, "taken_at": now_iso(), "taken_by": agent, "head": git_head(repo_resolved),
            "repo": str(repo_resolved), "entries": {rel: {"code": code, "sha256": _hash_or_none(repo_resolved / rel)}
                                                    for rel, code in sorted(st.items())}}
    atomic_write_json(reg.task_dir(task_id) / "start_snapshot.json", snap)
    reg._append_event(task_id, {"ts": snap["taken_at"], "agent": agent, "type": "snapshot",
                                "detail": {"entries": len(st), "head": snap["head"], "repo": str(repo_resolved)}})
    return {"entries": len(st), "head": snap["head"], "repo": str(repo_resolved)}


def postflight(reg: Registry, repo: Path, task_id: str, agent: str, persist: bool = True) -> Dict[str, Any]:
    """작업트리 일관성·기존 작업 보존·범위 밖 변경·비밀값 패턴을 점검한다.
    왜 WORKTREE_MISMATCH를 BLOCKED로 막고 저장하지 않는가: 같은 HEAD를 공유하는 다른 linked worktree에서
    postflight를 실행하면 깨끗한 트리 때문에 거짓 PASS가 나와 기존 BLOCKED 판정을 덮어쓸 수 있기 때문이다(M1.3 수정).
    한계: 같은 작업트리에서 두 에이전트가 동시에 파일을 바꿀 때 행위자를 OS 수준에서 구분하지는 못한다."""
    repo_resolved = Path(repo).resolve()
    task = reg.load(task_id)
    snap_p = reg.task_dir(task_id) / "start_snapshot.json"
    findings: List[Dict[str, Any]] = []
    if not snap_p.exists():
        findings.append({"level": "BLOCKED", "code": "NO_START_SNAPSHOT",
                         "message": "no start snapshot: cannot prove pre-existing work was preserved"})
        snap = {"entries": {}, "head": None}
    else:
        snap = json.loads(snap_p.read_text())

    head = git_head(repo_resolved)
    expected_task_wt = _norm_wt(task.get("worktree"))
    expected_snap_wt = _norm_wt(snap.get("repo"))
    expected_wt = expected_task_wt or expected_snap_wt
    wt_mismatch = ((expected_task_wt is not None and expected_task_wt != str(repo_resolved))
                   or (expected_snap_wt is not None and expected_snap_wt != str(repo_resolved)))
    if wt_mismatch:
        findings.append({
            "level": "BLOCKED",
            "code": "WORKTREE_MISMATCH",
            "message": f"postflight ran in {repo_resolved}, expected worktree {expected_wt}; refusing to judge/persist from another worktree",
        })
        return {"task_id": task_id, "checked_at": now_iso(), "checked_by": agent, "status": "BLOCKED", "head": head,
                "repo": str(repo_resolved), "expected_worktree": expected_wt,
                "changed_in_outputs": 0, "preserved_preexisting": 0, "damaged_preexisting": [],
                "changed": [], "out_of_scope": [], "findings": findings,
                "output_paths": task.get("output_paths") or [], "persisted": False}

    reg_pre = _registry_prefix(reg, repo_resolved)
    if reg_pre:
        snap["entries"] = {k: v for k, v in snap["entries"].items() if not path_in_prefixes(k, [reg_pre])}
    if snap.get("head") and head != snap["head"]:
        findings.append({"level": "WARN", "code": "HEAD_MOVED", "message": f"HEAD {snap['head'][:8]} -> {(head or '')[:8]}"})
    st = _status_without_registry(reg, repo_resolved)
    scope, outputs = task["scope_paths"], task.get("output_paths") or []

    preserved, damaged = 0, []
    for rel, e in snap["entries"].items():
        if path_in_prefixes(rel, scope):
            continue  # inside own scope: task may legitimately edit
        now = _hash_or_none(repo_resolved / rel)
        if now != e["sha256"]:
            damaged.append({"path": rel, "before": e["sha256"], "after": now})
        else:
            preserved += 1
    for d in damaged:
        findings.append({"level": "BLOCKED", "code": "PREEXISTING_CHANGED",
                         "message": f"pre-existing out-of-scope file changed: {d['path']}"})

    changed = []
    for rel, code in sorted(st.items()):
        before = snap["entries"].get(rel)
        if before is None or before["sha256"] != _hash_or_none(repo_resolved / rel):
            changed.append({"path": rel, "code": code})
    out_of_scope = [c["path"] for c in changed if not path_in_prefixes(c["path"], scope)]
    for p in out_of_scope:
        if p not in {d["path"] for d in damaged}:
            findings.append({"level": "BLOCKED", "code": "OUT_OF_SCOPE_CHANGE", "message": f"{p} is outside task scope"})
    for c in changed:
        if path_in_prefixes(c["path"], outputs):
            continue  # 선언된 출력(빌드·결과) 폴더: 생성물이 정상이고, 스캔하면 생성 코드의 필드명까지 오탐된다
        if c["path"] in COMMON_DOCS:
            findings.append({"level": "WARN", "code": "COMMON_DOC_DIRECT_EDIT",
                             "message": f"{c['path']} edited directly; prefer a change proposal"})
        if "__pycache__" in c["path"] or c["path"].endswith((".pyc", ".so")):
            findings.append({"level": "WARN", "code": "GENERATED_FILE", "message": f"generated file {c['path']} (do not commit)"})
        p = repo_resolved / c["path"]
        if p.is_file() and p.stat().st_size <= MAX_SCAN_BYTES:
            try:
                hits = find_secrets(p.read_text(errors="strict"))
            except UnicodeDecodeError:
                hits = []
            if hits:
                findings.append({"level": "BLOCKED", "code": "SECRET_PATTERN",
                                 "message": f"{c['path']}: {len(hits)} secret-like match(es) {hits[:3]}"})
    status = "BLOCKED" if any(f["level"] == "BLOCKED" for f in findings) else (
        "WARN" if findings else "PASS")
    rep = {"task_id": task_id, "checked_at": now_iso(), "checked_by": agent, "status": status, "head": head,
           "repo": str(repo_resolved),
           "changed_in_outputs": sum(1 for c in changed if path_in_prefixes(c["path"], outputs)),
           "preserved_preexisting": preserved, "damaged_preexisting": damaged,
           "changed": changed, "out_of_scope": out_of_scope, "findings": findings,
           "output_paths": outputs}
    if persist:
        reg.set_internal(task_id, agent, "last_postflight",
                         {"checked_at": rep["checked_at"], "status": status, "changed": len(changed),
                          "out_of_scope": len(out_of_scope), "damaged_preexisting": len(damaged),
                          "head": head, "repo": str(repo_resolved)}, "postflight")
        atomic_write_json(reg.task_dir(task_id) / "postflight.json", rep)
    return rep
