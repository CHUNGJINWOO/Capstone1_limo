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
                     now_iso, prefixes_overlap, redact, sha256_file)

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
    "open_issues", "next_steps", "notes", "blocked_reason", "output_paths", "keywords", "learning_notes", "change_kind", "dependency_paths", "labels",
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
        task.json이 진실(원자적 교체)이고, 빠진 이벤트는 지어내지 않고 '복구됨' 이벤트로 명시한다.
        M1.3 수정: 첫 생성(revision 1) 직후 이벤트 기록이 중단돼 events.jsonl이 비어 있는 경우(last is None)도
        누락으로 감지해 recovered_missing_event를 남긴다."""
        last = self._last_event_revision(task["task_id"])
        cur_rev = int(task.get("revision", 0))
        if cur_rev > 0 and (last is None or last < cur_rev):
            self._append_event(task["task_id"], {"ts": now_iso(), "agent": "harness", "type": "recovered_missing_event",
                                                 "revision": cur_rev,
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

    @staticmethod
    def _is_review_only_task(task: Dict[str, Any]) -> bool:
        """작업의 모든 완료 기준이 independent_review 증언만 요구하는 전용 검토 작업인지 판별한다."""
        criteria = task.get("criteria") or []
        return bool(criteria) and all(
            (c.get("accept_attestations") or ["harness_run"]) == ["independent_review"]
            for c in criteria
        )

    def _implementer_agents(self, task: Dict[str, Any]) -> set:
        """이 작업에서 구현·시험 실행에 참여한 에이전트 집합을 계산한다(reviewer 역할 인수자는 제외)."""
        impl = {
            h.get("agent") for h in task.get("owner_history", [])
            if h.get("role", "implementer") != "reviewer"
        } | {task.get("created_by")}
        if task.get("owner_role", "implementer") != "reviewer":
            impl.add(task.get("owner"))
        ev_dir = self.task_dir(task["task_id"]) / "evidence"
        if ev_dir.exists():
            for p in ev_dir.glob("*.json"):
                try:
                    rec = json.loads(p.read_text())
                except (OSError, json.JSONDecodeError):
                    continue
                if rec.get("attestation") == "harness_run":
                    impl.add(rec.get("agent"))
        impl.discard(None)
        return impl

    def _assert_write_authority(self, task: Dict[str, Any], agent: str, *, session: Optional[str] = None,
                                epoch: Optional[int] = None, require_active_lease: bool = True) -> None:
        """모든 상태 변경·갱신·증거 발행이 공유하는 단일 쓰기 권한 계약(M1.3 통합).
        왜 필요한가: 기존에는 evidence만 owner_session과 활성 세션을 검사하고, update/transition/heartbeat/release는
        Agent ID만 보아 해제된 Lease나 교체된 옛 세션이 상태를 수정하거나 Lease를 되살릴 수 있었다.
        검사 순서: (1) owner 일치 → (2) 활성 Lease 확인 → (3) 작업에 묶인 owner_session 일치 →
        (4) Agent Registry에 등록된 세션이면 소속 Agent 일치·활성 상태 확인 → (5) lease_epoch 일치.
        한계: 협조적 하네스 계약이며 동일 OS 사용자의 직접 파일 편집은 막지 못한다."""
        tid = task["task_id"]
        if task.get("owner") != agent:
            raise OwnershipError(f"{tid} is owned by {task.get('owner')}, not {agent}; use takeover")
        if require_active_lease and not self.lease_active(task):
            raise OwnershipError(f"{tid}: lease is not active (released or expired); use takeover to reacquire")
        bound_session = task.get("owner_session")
        if bound_session and session != bound_session:
            raise OwnershipError(f"{tid} is bound to session {bound_session}, not {session} (pass --session {bound_session})")
        if session:
            from .agents import AgentRegistry  # 순환 import 방지를 위해 함수 안에서 가져온다
            ar = AgentRegistry(self.root)
            try:
                sess_rec = ar.session(session)
            except ValueError:
                sess_rec = None
            if sess_rec is not None:
                if sess_rec.get("agent_id") != agent:
                    raise OwnershipError(f"session {session} belongs to {sess_rec.get('agent_id')}, not {agent}")
                if not ar.session_active(session):
                    raise OwnershipError(f"session {session} has ended (superseded or closed); start/take over with the current session")
        if epoch is not None and int(task.get("lease_epoch", 1)) != int(epoch):
            raise OwnershipError(f"{tid}: lease epoch changed {epoch} -> {task.get('lease_epoch')} (task was taken over)")

    # ------------------------------------------------------------ operations
    def create(self, spec: Dict[str, Any], agent: str, lease_minutes: int = 120, allow_shared_scope: bool = False,
               session: Optional[str] = None) -> Dict[str, Any]:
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
                "owner_role": "implementer",
                "lease_expires_at": self._new_lease(lease_minutes),
                "lease_epoch": 1,
                # 담당 이력: 담당자가 바뀌어도 덮어쓰지 않고 뒤에 추가만 한다(최초·이전·현재 담당자 및 역할 추적).
                "owner_session": session,
                "owner_history": [{"agent": agent, "session": session, "role": "implementer",
                                   "since": now_iso(), "reason": "create", "epoch": 1}],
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

    def update(self, task_id: str, agent: str, expected_revision: int, changes: Dict[str, Any], note: str = "",
               session: Optional[str] = None, epoch: Optional[int] = None) -> Dict[str, Any]:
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
                self._assert_write_authority(task, agent, session=session, epoch=epoch, require_active_lease=True)
                if "scope_paths" in changes:
                    c = self.scope_conflicts(changes["scope_paths"], agent, exclude=task_id)
                    if c:
                        raise ScopeConflict(json.dumps(c, ensure_ascii=False))
                before = {k: task.get(k) for k in changes}
                task.update(changes)
                return self._write(task, agent, "update", {"changed": sorted(changes), "before": before, "note": note})

    def transition(self, task_id: str, agent: str, expected_revision: int, new_state: str, note: str = "",
                   verification_overall: Optional[str] = None, session: Optional[str] = None,
                   epoch: Optional[int] = None, repo: Optional[Path] = None) -> Dict[str, Any]:
        """작업 상태를 전이한다. done 전이는 캐시된 last_verification만 믿지 않고,
        실시간 verify(STALE·명령 변경·작업트리 불일치 검출)와 Postflight BLOCKED 여부를 함께 검증한다(M1.3 수정)."""
        if new_state not in TASK_STATES:
            raise HarnessError(f"unknown state {new_state}")
        with self._rmw(task_id, expected_revision) as task:
            self._assert_write_authority(task, agent, session=session, epoch=epoch, require_active_lease=True)
            cur = task["state"]
            if new_state not in ALLOWED_TRANSITIONS[cur]:
                raise HarnessError(f"transition {cur} -> {new_state} not allowed")
            if new_state == "done":
                self._verify_done_preconditions(task, agent, repo=repo)
            if new_state == "blocked" and not note:
                raise HarnessError("blocked requires a reason note")
            task["state"] = new_state
            if new_state == "blocked":
                task["blocked_reason"] = note
            return self._write(task, agent, "transition", {"from": cur, "to": new_state, "note": note})

    def _verify_done_preconditions(self, task: Dict[str, Any], agent: str, repo: Optional[Path] = None) -> None:
        """done 전이 직전 필수 조건 검사:
        (1) 현재 작업트리/범위/명령 계약 기준 실시간 검증이 VERIFIED일 것(캐시된 과거 VERIFIED로 STALE 통과 금지)
        (2) Postflight가 BLOCKED 상태가 아닐 것(예외: 사용자가 'done_with_postflight_blocked'를 명시 승인한 경우)."""
        target_repo: Optional[Path] = None
        if repo is not None:
            target_repo = Path(repo).resolve()
        elif self.repo is not None:
            target_repo = self.repo.resolve()
        elif task.get("worktree") and Path(task["worktree"]).exists():
            target_repo = Path(task["worktree"]).resolve()

        tid = task["task_id"]
        if target_repo is not None:
            from .evidence import verify as live_verify
            from .postflight import postflight as live_postflight
            ver = live_verify(self, target_repo, tid, agent, persist=False)
            if ver.get("overall") != "VERIFIED":
                reasons = [f"{c['criterion']}={c['verdict']}" for c in ver.get("criteria", []) if c.get("verdict") != "VERIFIED"]
                detail = ", ".join(reasons) if reasons else ver.get("note", "")
                raise HarnessError(f"done requires live verify to be VERIFIED (found {ver.get('overall')!r}: {detail})")
            snap_exists = (self.task_dir(tid) / "start_snapshot.json").exists()
            if snap_exists:
                pf = live_postflight(self, target_repo, tid, agent, persist=False)
                pf_status = pf.get("status")
            else:
                pf_status = (task.get("last_postflight") or {}).get("status")
        else:
            last = task.get("last_verification") or {}
            if last.get("overall") != "VERIFIED":
                raise HarnessError("done requires the last `verify` result to be VERIFIED "
                                   f"(found {last.get('overall')!r}); record failures and keep the task open")
            pf_status = (task.get("last_postflight") or {}).get("status")

        if pf_status == "BLOCKED":
            approved = any(a.get("action") == "done_with_postflight_blocked" for a in task.get("approvals", []))
            if not approved:
                raise HarnessError(
                    "done refused: postflight is BLOCKED; resolve out-of-scope/pre-existing/worktree issues "
                    "or record explicit user approval for action 'done_with_postflight_blocked'"
                )

    def heartbeat(self, task_id: str, agent: str, lease_minutes: int = 120,
                  session: Optional[str] = None, epoch: Optional[int] = None) -> Dict[str, Any]:
        """활성 Lease의 만료 시각만 연장한다. 해제·만료된 Lease는 heartbeat로 되살릴 수 없고 takeover가 필요하다(M1.3 수정)."""
        with self._rmw(task_id, None) as task:
            self._assert_write_authority(task, agent, session=session, epoch=epoch, require_active_lease=True)
            task["lease_expires_at"] = self._new_lease(lease_minutes)
            return self._write(task, agent, "heartbeat", {})

    def release(self, task_id: str, agent: str, handoff_status: str = "ready",
                session: Optional[str] = None, epoch: Optional[int] = None) -> Dict[str, Any]:
        """Lease를 해제한다. M1.3 수정: 활성 Lease·세션을 검증하고, handoff.md가 실제로 없거나
        기록된 SHA-256과 다르면 거짓으로 'ready'를 기록하지 않고 missing_handoff/stale_handoff로 강등한다."""
        with self._rmw(task_id, None) as task:
            self._assert_write_authority(task, agent, session=session, epoch=epoch, require_active_lease=True)
            effective_status = handoff_status
            if handoff_status == "ready":
                hp = self.task_dir(task_id) / "handoff.md"
                meta = task.get("handoff_meta") or {}
                if not hp.is_file():
                    effective_status = "missing_handoff"
                elif meta.get("sha256") and sha256_file(hp) != meta["sha256"]:
                    effective_status = "stale_handoff"
            task["lease_expires_at"] = None
            task["handoff_status"] = effective_status
            return self._write(task, agent, "release", {"requested_handoff_status": handoff_status,
                                                        "handoff_status": effective_status})

    def takeover(self, task_id: str, agent: str, reason: str, user_approval_note: str = "", lease_minutes: int = 120,
                 session: Optional[str] = None, prev_session_ended: bool = False,
                 allow_shared_scope: bool = False, role: Optional[str] = None) -> Dict[str, Any]:
        """작업 소유권과 Lease를 인계받는다(M1.3 강화).
        잠금 순서: 항상 registry(.registry.lock) → task(.lock) 순서를 지켜 교착 상태를 방지한다.
        검사: (1) 이전 세션 종료 여부는 잠금 안에서 AgentRegistry로 재확인, (2) 새 소유자 기준 다른 에이전트와의
        scope_paths 충돌을 재검사(인수 후 범위 중복 방지), (3) 전용 검토 작업 또는 --role reviewer 인수는
        reviewer 역할로 분리해 독립 검토자의 자기 검토 오판을 막되 구현자의 reviewer 사칭은 차단한다."""
        if not reason:
            raise HarnessError("takeover requires a reason")
        if role is not None and role not in ("implementer", "reviewer"):
            raise HarnessError(f"role must be 'implementer' or 'reviewer', got {role!r}")
        with self._lock(self.root / ".registry.lock"):
            with self._rmw(task_id, None) as task:
                prev = task.get("owner")
                prev_session = task.get("owner_session")
                if prev == agent and (session is None or session == prev_session) and self.lease_active(task):
                    raise HarnessError("already owner")

                from .agents import AgentRegistry
                ar = AgentRegistry(self.root)
                # 새 세션이 등록돼 있으면 소속 Agent와 활성 상태를 잠금 안에서 확인한다.
                if session:
                    try:
                        new_s = ar.session(session)
                    except ValueError:
                        new_s = None
                    if new_s is not None:
                        if new_s.get("agent_id") != agent:
                            raise OwnershipError(f"session {session} belongs to {new_s.get('agent_id')}, not {agent}")
                        if not ar.session_active(session):
                            raise OwnershipError(f"cannot takeover with ended/superseded session {session}")

                # 같은 에이전트의 새 세션 이어받기 판단도 잠금 안에서 직접 검증한다(CLI 사전 조회 경쟁 방지).
                actual_prev_ended = prev_session_ended
                if prev == agent and prev_session:
                    try:
                        ar.session(prev_session)
                        actual_prev_ended = not ar.session_active(prev_session)
                    except ValueError:
                        actual_prev_ended = prev_session_ended
                same_agent_resume = prev == agent and actual_prev_ended

                if self.lease_active(task) and not user_approval_note and not same_agent_resume:
                    raise OwnershipError(f"{task_id}: lease of {prev} active until {task['lease_expires_at']}; "
                                         "wait, ask the owner to release, or record a user approval note")

                # 인수 후 범위 중복 방지: 새 소유자 기준으로 다른 에이전트의 진행 중 작업과 겹치는지 검사한다.
                raw_conflicts = self.scope_conflicts(task.get("scope_paths", []), agent, exclude=task_id)
                already_shared = set(task.get("shared_scope_with") or [])
                conflicts = [c for c in raw_conflicts if c["task_id"] not in already_shared]
                if conflicts and not allow_shared_scope:
                    raise ScopeConflict(json.dumps(conflicts, ensure_ascii=False))
                if conflicts and allow_shared_scope:
                    task["shared_scope_with"] = sorted(already_shared | {c["task_id"] for c in conflicts})

                # 역할 분리: 전용 독립 검토 작업(모든 기준이 independent_review)을 구현 참여자가 아닌 에이전트가 인수하면
                # 자동으로 reviewer 역할을 부여한다. 반대로 구현에 참여한 에이전트는 reviewer 역할을 맡을 수 없다.
                impl_agents = self._implementer_agents(task)
                if role is None:
                    effective_role = "reviewer" if (self._is_review_only_task(task) and agent not in impl_agents) else "implementer"
                else:
                    effective_role = role
                if effective_role == "reviewer" and agent in impl_agents:
                    raise OwnershipError(f"{agent} already participated as implementer/runner on {task_id}; cannot take over as reviewer")

                task["owner"] = agent
                task["owner_role"] = effective_role
                task["lease_expires_at"] = self._new_lease(lease_minutes)
                task["lease_epoch"] = int(task.get("lease_epoch", 1)) + 1  # fencing token: old owner's later writes are detectable
                task["owner_session"] = session
                task.setdefault("owner_history", []).append({"agent": agent, "session": session, "role": effective_role,
                                                             "since": now_iso(), "reason": reason,
                                                             "from_agent": prev, "from_session": prev_session,
                                                             "epoch": task["lease_epoch"],
                                                             "user_approval_note": user_approval_note})
                task["handoff_status"] = "taken_over"
                return self._write(task, agent, "takeover", {"from": prev, "reason": reason, "role": effective_role,
                                                             "user_approval_note": user_approval_note,
                                                             "shared_conflicts": [c["task_id"] for c in conflicts]})

    def check_owner(self, task_id: str, agent: str, epoch: Optional[int] = None, session: Optional[str] = None,
                    require_active_lease: bool = True) -> Dict[str, Any]:
        """현재 활성 소유자·세션·Lease·Epoch를 작업 잠금 안에서 일관되게 검증한다."""
        with self._lock(self.task_dir(task_id) / ".lock"):
            t = self.load(task_id)
            self._assert_write_authority(t, agent, session=session, epoch=epoch, require_active_lease=require_active_lease)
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
        """For harness-produced fields (last_verification, last_postflight, handoff_status, handoff_meta)."""
        return self.set_internal_many(task_id, agent, {field: value}, event_type)

    def set_internal_many(self, task_id: str, agent: str, updates: Dict[str, Any], event_type: str) -> Dict[str, Any]:
        """하네스 내부 필드 여러 개(예: handoff 게시 시 검증·postflight·handoff_meta)를 단일 revision으로 원자 갱신한다."""
        allowed = {"last_verification", "last_postflight", "handoff_status", "handoff_meta", "last_context", "evidence_index"}
        bad = set(updates) - allowed
        if bad:
            raise HarnessError(f"invalid internal fields: {sorted(bad)}")
        with self._rmw(task_id, None) as task:
            task.update(updates)
            detail = {"field": next(iter(updates))} if len(updates) == 1 else {"fields": sorted(updates)}
            return self._write(task, agent, event_type, detail)
