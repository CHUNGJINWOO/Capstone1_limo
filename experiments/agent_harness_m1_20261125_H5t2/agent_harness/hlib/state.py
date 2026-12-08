"""Task Registry(작업 레지스트리): 여러 AI 에이전트가 같은 작업 상태를 안전하게 공유하기 위한 저장소.

왜 필요한가
  에이전트가 사용량 한도·대화 종료로 중단되면 "어디까지 했는지"가 대화 안에만 남아 사라진다. 작업 목표·범위·완료 기준·
  증거·다음 단계를 파일로 남겨, 다른 에이전트(또는 사람)가 그대로 이어받게 한다.

저장 구조 (기본 <git-common-dir>/agent_harness: 모든 worktree가 공유, Git에 커밋되지 않음)
  tasks/<task_id>/task.json        현재 상태. 쓸 때마다 revision +1, 임시 파일 + os.replace로 원자적 교체
  tasks/<task_id>/events.jsonl     추가 전용(append-only) 이력. 지우거나 고쳐 쓰지 않는다
  tasks/<task_id>/evidence/, logs/ 증거와 시험 로그 (evidence.py)
  .registry.lock                   작업 생성·범위 변경을 직렬화하는 전역 잠금

동시성 제어 (왜 두 겹인가)
  1) flock(파일 잠금): 같은 순간 두 프로세스가 읽고-고치고-쓰는(read-modify-write) 구간을 겹치지 않게 한다.
     프로세스가 죽으면 커널이 잠금을 자동 해제하므로 "영원히 잠긴" 상태가 생기지 않는다.
  2) expected_revision(낙관적 동시성): 에이전트가 몇 분 전에 읽은 상태를 근거로 쓰려 하면, 그 사이 다른 쓰기가 있었는지
     revision으로 확인해 RevisionConflict를 낸다. 잠금만으로는 "오래된 판단으로 덮어쓰기(lost update)"를 막지 못한다.
  잠금 순서는 항상 registry → task 이다(교착 상태 deadlock 방지).

소유권과 Lease
  작업마다 owner 한 명과 lease 만료 시각이 있다. 다른 에이전트는 lease가 만료됐거나 사용자 승인 메모가 있을 때만
  takeover 할 수 있고, 그때 lease_epoch(펜싱 토큰 fencing token)가 1 증가한다. 이전 소유자가 늦게 끝낸 시험 결과는
  epoch 불일치로 무효 처리된다(evidence.py).

한계: 이 규칙들은 하네스를 거칠 때만 적용되는 협조적(cooperative) 규칙이다. 같은 사용자 권한의 프로세스는 파일을
직접 고칠 수 있으므로 운영체제 수준 접근 제어가 아니다.
"""
from __future__ import annotations

import contextlib
import datetime as _dt
import fcntl
import json
import os
import re
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

from .common import (SCHEMA_VERSION, TASK_STATES, TERMINAL_STATES, atomic_write_json, normalize_rel_paths,
                     now_iso, prefixes_overlap, redact)

STATE_MARKER = ".agent_harness_state"
PATH_FIELDS = ("scope_paths", "output_paths", "dependency_paths")

TASK_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{2,80}$")

# 작업 상태 전이표. design → implementing → verifying → review → integrating → done 흐름을 기본으로 하고,
# 어느 단계에서든 blocked(사유 필수)·abandoned로 갈 수 있다. done/abandoned는 종단 상태라 되돌릴 수 없다
# (완료 기록을 조용히 바꾸지 못하게). 다시 작업하려면 새 작업을 만든다.
ALLOWED_TRANSITIONS = {
    "proposed": {"design", "implementing", "blocked", "abandoned"},
    "design": {"implementing", "blocked", "abandoned", "review"},
    "implementing": {"verifying", "design", "blocked", "abandoned"},
    "verifying": {"implementing", "review", "blocked", "done", "abandoned"},
    "review": {"implementing", "verifying", "integrating", "done", "blocked", "abandoned"},
    "integrating": {"verifying", "done", "blocked", "abandoned"},
    "blocked": {"design", "implementing", "verifying", "review", "abandoned"},
    "done": set(),
    "abandoned": set(),
}

# 소유자가 update로 바꿀 수 있는 필드(허용 목록 allowlist). owner·state·revision·lease 같은 제어 필드는
# 전용 연산(takeover, transition 등)으로만 바뀌게 해서, 일반 갱신으로 소유권을 가로채지 못하게 한다.
# Fields an owner may set through `update`. Ownership/state/revision have dedicated operations.
MUTABLE_FIELDS = {
    "title", "goal", "model", "reasoning_effort", "branch", "worktree", "base_commit", "scope_paths",
    "related_docs", "related_sources", "depends_on", "criteria", "approvals_required", "test_commands",
    "open_issues", "next_steps", "notes", "blocked_reason", "output_paths", "keywords", "learning_notes", "change_kind", "dependency_paths",
}


class HarnessError(Exception):
    pass


class RevisionConflict(HarnessError):
    pass


class ScopeConflict(HarnessError):
    pass


class OwnershipError(HarnessError):
    pass


def _parse(ts: str) -> _dt.datetime:
    return _dt.datetime.fromisoformat(ts)


class Registry:
    def __init__(self, state_dir: Path, repo: Optional[Path] = None):
        self.root = Path(state_dir)
        self.repo = Path(repo) if repo else None
        self.tasks_dir = self.root / "tasks"
        self.tasks_dir.mkdir(parents=True, exist_ok=True)
        marker = self.root / STATE_MARKER
        if not marker.exists():
            marker.write_text("agent harness state directory (safe to exclude from postflight)\n")
        self.last_corrupt_event_lines = 0

    def registry_prefix(self) -> Optional[str]:
        """Repo-relative path of this state dir when it lives inside self.repo, else None."""
        if self.repo is None:
            return None
        try:
            rel = self.root.resolve().relative_to(self.repo.resolve())
        except ValueError:
            return None
        return str(rel)

    def _normalize(self, spec: Dict[str, Any]) -> None:
        for f in PATH_FIELDS:
            if f in spec and spec[f] is not None:
                try:
                    spec[f] = normalize_rel_paths(spec[f], self.repo, f)
                except ValueError as e:
                    raise HarnessError(str(e))
        pre = self.registry_prefix()
        if pre is not None:
            if pre in ("", "."):
                raise HarnessError("state dir must not be the repository root")
            for f in PATH_FIELDS:
                if spec.get(f) and prefixes_overlap(spec[f], [pre]):
                    raise HarnessError(f"{f} overlaps the harness state dir {pre}")

    # ------------------------------------------------------------ locking / io
    @contextlib.contextmanager
    def _lock(self, path: Path) -> Iterator[None]:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "a+") as fh:
            fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(fh.fileno(), fcntl.LOCK_UN)

    def task_dir(self, task_id: str) -> Path:
        if not TASK_ID_RE.match(task_id):
            raise HarnessError(f"invalid task id {task_id!r}")
        return self.tasks_dir / task_id

    def _append_event(self, task_id: str, event: Dict[str, Any]) -> None:
        line = json.dumps(event, ensure_ascii=False, sort_keys=True)
        line, _ = redact(line)
        p = self.task_dir(task_id) / "events.jsonl"
        fd = os.open(p, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
        try:
            os.write(fd, (line + "\n").encode())
            os.fsync(fd)
        finally:
            os.close(fd)

    def load(self, task_id: str) -> Dict[str, Any]:
        p = self.task_dir(task_id) / "task.json"
        if not p.exists():
            raise HarnessError(f"unknown task {task_id}")
        return json.loads(p.read_text())

    def events(self, task_id: str) -> List[Dict[str, Any]]:
        p = self.task_dir(task_id) / "events.jsonl"
        if not p.exists():
            return []
        out, bad = [], 0
        for l in p.read_text(errors="replace").splitlines():
            if not l.strip():
                continue
            try:
                out.append(json.loads(l))
            except json.JSONDecodeError:
                bad += 1  # torn last line after a crash: report, never rewrite history
        self.last_corrupt_event_lines = bad
        return out

    def list(self) -> List[Dict[str, Any]]:
        out = []
        for d in sorted(self.tasks_dir.iterdir()):
            if (d / "task.json").exists():
                try:
                    out.append(json.loads((d / "task.json").read_text()))
                except json.JSONDecodeError as e:
                    raise HarnessError(f"corrupt task record {d.name}/task.json: {e}")
        return out

    # ------------------------------------------------------------ helpers
    @staticmethod
    def lease_active(task: Dict[str, Any], at: Optional[_dt.datetime] = None) -> bool:
        exp = task.get("lease_expires_at")
        if not exp:
            return False
        at = at or _dt.datetime.now().astimezone()
        return _parse(exp) > at

    def _new_lease(self, minutes: int) -> str:
        return (_dt.datetime.now().astimezone() + _dt.timedelta(minutes=minutes)).isoformat(timespec="seconds")

    # 범위 충돌: 다른 에이전트가 소유한 진행 중 작업과 경로 접두어(prefix)가 겹치는지 본다.
    # 예) "pkg"와 "pkg/sub"는 겹친다. 같은 에이전트의 작업끼리는 충돌로 보지 않는다(한 에이전트가 순서대로 처리).
    def scope_conflicts(self, scope_paths: List[str], agent: str, exclude: Optional[str] = None) -> List[Dict[str, Any]]:
        out = []
        for t in self.list():
            if t["task_id"] == exclude or t["state"] in TERMINAL_STATES:
                continue
            if t.get("owner") == agent:
                continue
            ov = prefixes_overlap(scope_paths, t.get("scope_paths", []))
            if ov:
                out.append({"task_id": t["task_id"], "owner": t.get("owner"), "overlap": ov,
                            "lease_active": self.lease_active(t), "state": t["state"]})
        return out

    # 모든 상태 변경의 단일 출구: revision 증가 → task.json 원자적 교체 → 이벤트 추가.
    # 순서상 task.json이 먼저라서, 사이에 프로세스가 죽으면 이벤트 한 줄이 빠질 수 있다 → _reconcile이 다음 쓰기에서 표시.
    def _write(self, task: Dict[str, Any], agent: str, event_type: str, detail: Dict[str, Any]) -> Dict[str, Any]:
        task["revision"] = int(task.get("revision", 0)) + 1
        task["updated_at"] = now_iso()
        task["updated_by"] = agent
        atomic_write_json(self.task_dir(task["task_id"]) / "task.json", task)
        self._append_event(task["task_id"], {"ts": task["updated_at"], "agent": agent, "type": event_type,
                                             "revision": task["revision"], "detail": detail})
        return task

    def _last_event_revision(self, task_id: str) -> Optional[int]:
        p = self.task_dir(task_id) / "events.jsonl"
        if not p.exists():
            return None
        with open(p, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - 65536))
            tail = f.read().decode(errors="replace").splitlines()
        for line in reversed(tail):
            try:
                ev = json.loads(line)
            except json.JSONDecodeError:
                continue
            if "revision" in ev:
                return int(ev["revision"])
        return None

    def _reconcile(self, task: Dict[str, Any]) -> None:
        """task.json 교체와 이벤트 추가 사이에 프로세스가 죽으면 기록이 한 칸 어긋난다(kill -9 시험으로 확인).
        task.json이 진실(원자적 교체)이고, 빠진 이벤트는 지어내지 않고 '복구됨' 이벤트로 명시한다."""
        last = self._last_event_revision(task["task_id"])
        if last is not None and last < int(task["revision"]):
            self._append_event(task["task_id"], {"ts": now_iso(), "agent": "harness", "type": "recovered_missing_event",
                                                 "revision": int(task["revision"]),
                                                 "detail": {"last_logged_revision": last,
                                                            "note": "previous writer died after task.json replace; event lost"}})

    @contextlib.contextmanager
    def _rmw(self, task_id: str, expected_revision: Optional[int]) -> Iterator[Dict[str, Any]]:
        with self._lock(self.task_dir(task_id) / ".lock"):
            task = self.load(task_id)
            self._reconcile(task)
            if expected_revision is not None and int(task["revision"]) != int(expected_revision):
                raise RevisionConflict(
                    f"{task_id}: expected revision {expected_revision}, found {task['revision']} "
                    f"(last update by {task.get('updated_by')} at {task.get('updated_at')}); reload and retry")
            yield task

    # ------------------------------------------------------------ operations
    def create(self, spec: Dict[str, Any], agent: str, lease_minutes: int = 120, allow_shared_scope: bool = False) -> Dict[str, Any]:
        tid = spec.get("task_id", "")
        tdir = self.task_dir(tid)
        if not spec.get("title") or not spec.get("goal"):
            raise HarnessError("title and goal are required")
        if not spec.get("scope_paths"):
            raise HarnessError("scope_paths (allowed modification prefixes) are required")
        spec = dict(spec)
        self._normalize(spec)
        with self._lock(self.root / ".registry.lock"):
            if (tdir / "task.json").exists():
                raise HarnessError(f"task {tid} already exists")
            conflicts = self.scope_conflicts(spec["scope_paths"], agent)
            if conflicts and not allow_shared_scope:
                raise ScopeConflict(json.dumps(conflicts, ensure_ascii=False))
            task = {k: spec.get(k) for k in MUTABLE_FIELDS if k in spec}
            task.update({
                "schema_version": SCHEMA_VERSION,
                "task_id": tid,
                "state": "proposed",
                "owner": agent,
                "lease_expires_at": self._new_lease(lease_minutes),
                "lease_epoch": 1,
                "created_at": now_iso(),
                "created_by": agent,
                "revision": 0,
                "shared_scope_with": [c["task_id"] for c in conflicts],
                "handoff_status": "none",
                "approvals": [],
            })
            for k, default in (("criteria", []), ("test_commands", []), ("depends_on", []), ("open_issues", []),
                               ("next_steps", []), ("approvals_required", []), ("related_docs", []),
                               ("related_sources", [])):
                task.setdefault(k, default)
                if task[k] is None:
                    task[k] = default
            tdir.mkdir(parents=True, exist_ok=True)
            return self._write(task, agent, "create", {"conflicts": conflicts})

    def _require_owner(self, task: Dict[str, Any], agent: str) -> None:
        if task.get("owner") != agent:
            raise OwnershipError(f"{task['task_id']} is owned by {task.get('owner')}; use takeover")

    def update(self, task_id: str, agent: str, expected_revision: int, changes: Dict[str, Any], note: str = "") -> Dict[str, Any]:
        bad = set(changes) - MUTABLE_FIELDS
        if bad:
            raise HarnessError(f"fields not updatable here: {sorted(bad)}")
        changes = dict(changes)
        self._normalize(changes)
        # Lock order is always registry -> task (create takes only the registry lock), so no deadlock;
        # holding the registry lock makes "check other tasks' scopes, then write" atomic.
        reg_lock = self._lock(self.root / ".registry.lock") if "scope_paths" in changes else contextlib.nullcontext()
        with reg_lock:
            with self._rmw(task_id, expected_revision) as task:
                self._require_owner(task, agent)
                if "scope_paths" in changes:
                    c = self.scope_conflicts(changes["scope_paths"], agent, exclude=task_id)
                    if c:
                        raise ScopeConflict(json.dumps(c, ensure_ascii=False))
                before = {k: task.get(k) for k in changes}
                task.update(changes)
                return self._write(task, agent, "update", {"changed": sorted(changes), "before": before, "note": note})

    def transition(self, task_id: str, agent: str, expected_revision: int, new_state: str, note: str = "",
                   verification_overall: Optional[str] = None) -> Dict[str, Any]:
        if new_state not in TASK_STATES:
            raise HarnessError(f"unknown state {new_state}")
        with self._rmw(task_id, expected_revision) as task:
            self._require_owner(task, agent)
            cur = task["state"]
            if new_state not in ALLOWED_TRANSITIONS[cur]:
                raise HarnessError(f"transition {cur} -> {new_state} not allowed")
            if new_state == "done":
                last = task.get("last_verification") or {}
                if last.get("overall") != "VERIFIED":
                    raise HarnessError("done requires the last `verify` result to be VERIFIED "
                                       f"(found {last.get('overall')!r}); record failures and keep the task open")
            if new_state == "blocked" and not note:
                raise HarnessError("blocked requires a reason note")
            task["state"] = new_state
            if new_state == "blocked":
                task["blocked_reason"] = note
            return self._write(task, agent, "transition", {"from": cur, "to": new_state, "note": note})

    def heartbeat(self, task_id: str, agent: str, lease_minutes: int = 120) -> Dict[str, Any]:
        with self._rmw(task_id, None) as task:
            self._require_owner(task, agent)
            task["lease_expires_at"] = self._new_lease(lease_minutes)
            return self._write(task, agent, "heartbeat", {})

    def release(self, task_id: str, agent: str, handoff_status: str = "ready") -> Dict[str, Any]:
        with self._rmw(task_id, None) as task:
            self._require_owner(task, agent)
            task["lease_expires_at"] = None
            task["handoff_status"] = handoff_status
            return self._write(task, agent, "release", {"handoff_status": handoff_status})

    def takeover(self, task_id: str, agent: str, reason: str, user_approval_note: str = "", lease_minutes: int = 120) -> Dict[str, Any]:
        if not reason:
            raise HarnessError("takeover requires a reason")
        with self._rmw(task_id, None) as task:
            prev = task.get("owner")
            if prev == agent:
                raise HarnessError("already owner")
            if self.lease_active(task) and not user_approval_note:
                raise OwnershipError(f"{task_id}: lease of {prev} active until {task['lease_expires_at']}; "
                                     "wait, ask the owner to release, or record a user approval note")
            task["owner"] = agent
            task["lease_expires_at"] = self._new_lease(lease_minutes)
            task["lease_epoch"] = int(task.get("lease_epoch", 1)) + 1  # fencing token: old owner's later writes are detectable
            task["handoff_status"] = "taken_over"
            return self._write(task, agent, "takeover", {"from": prev, "reason": reason,
                                                         "user_approval_note": user_approval_note})

    def check_owner(self, task_id: str, agent: str, epoch: Optional[int] = None) -> Dict[str, Any]:
        """Raise unless `agent` currently owns the task (and, if given, still under the same lease epoch)."""
        t = self.load(task_id)
        if t.get("owner") != agent:
            raise OwnershipError(f"{task_id} is owned by {t.get('owner')}, not {agent}")
        if epoch is not None and int(t.get("lease_epoch", 1)) != int(epoch):
            raise OwnershipError(f"{task_id}: lease epoch changed {epoch} -> {t.get('lease_epoch')} (task was taken over)")
        return t

    def record_approval(self, task_id: str, agent: str, action: str, user_quote: str) -> Dict[str, Any]:
        """Records that the USER approved `action` (quote of the user's words). Advisory: the harness cannot
        verify that a human actually typed it."""
        if not user_quote.strip():
            raise HarnessError("approval needs the user's own words (quote)")
        with self._rmw(task_id, None) as task:
            task.setdefault("approvals", []).append({"action": action, "user_quote": user_quote,
                                                     "recorded_by": agent, "recorded_at": now_iso()})
            return self._write(task, agent, "approval", {"action": action})

    def set_internal(self, task_id: str, agent: str, field: str, value: Any, event_type: str) -> Dict[str, Any]:
        """For harness-produced fields (last_verification, last_postflight, handoff_status)."""
        assert field in {"last_verification", "last_postflight", "handoff_status", "last_context", "evidence_index"}
        with self._rmw(task_id, None) as task:
            task[field] = value
            return self._write(task, agent, event_type, {"field": field})
