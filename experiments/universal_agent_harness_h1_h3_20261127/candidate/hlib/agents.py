"""Agent Registry: 개발 에이전트(claude-01, claude-02, codex-01, antigravity-01 …)의 신원·세션·상태를 관리한다.

왜 필요한가
  Task Registry의 owner는 지금까지 "Claude Code" 같은 자유 문자열이었다. 같은 제품을 두 창에서 쓰거나(claude-01/02),
  모델을 바꾸거나, 사용량 한도로 세션이 끊기면 "누가 어떤 모델로 언제 무엇을 했는지"를 구분할 수 없다.
  - Agent ID   : 사람이 정한 고정 이름. 모델을 바꿔도 유지된다(예: claude-01).
  - Session ID : 실행 세션마다 새로 만든다(UUID). 같은 에이전트라도 세션이 다르면 다른 실행이다.
  - 모델·추론 강도·남은 사용량은 자동으로 알 수 없는 경우가 많다 → 사람이 입력하거나 "UNKNOWN"으로 남긴다.
    추정값을 측정값처럼 저장하지 않도록 값마다 source(manual|auto|unknown)를 함께 기록한다.

저장 구조 (<state>/agents/)
  <agent_id>.json         현재 프로필·상태 (revision 증가, 원자적 교체)
  <agent_id>.events.jsonl 프로필 변경·상태 변경·세션 시작/종료 이력 (append-only — 담당자가 바뀌어도 덮어쓰지 않음)
  sessions/<session_id>.json  세션 기록(모델·강도·시작/종료·종료 사유)

상태 (manual 상태와 detected 상태를 분리)
  AVAILABLE | RUNNING | PAUSED | BLOCKED | RATE_LIMITED | OFFLINE | UNKNOWN
  - manual_status : 사람이 정한 상태(예: RATE_LIMITED, 사용 한도 도달).
  - detected      : heartbeat 시각으로 계산한 상태(최근 heartbeat 없으면 OFFLINE 후보). 자동 감지가 불가능하면 UNKNOWN.
보안: API 키·토큰·비밀번호·세션 인증 토큰을 저장하지 않는다. 모든 자유 입력 필드를 비밀값 패턴으로 검사해 거부한다.
Task Registry와의 연결: 작업 owner = agent_id, owner_session = session_id. takeover 시 이전 세션의 lease와 증거 제출 권한이
무효화된다(state.py의 lease_epoch 펜싱 재사용 — 같은 기능을 새로 만들지 않음).
"""
from __future__ import annotations

import contextlib
import datetime as _dt
import fcntl
import json
import os
import re
import uuid
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

from .common import atomic_write_json, find_secrets, now_iso, write_new_file_atomic

AGENT_ID_RE = re.compile(r"^[a-z][a-z0-9]*(-[a-z0-9]+)*$")
STATUSES = ["AVAILABLE", "RUNNING", "PAUSED", "BLOCKED", "RATE_LIMITED", "OFFLINE", "UNKNOWN"]
PROFILE_FIELDS = ["name", "provider", "client", "model", "effort", "worktree", "branch", "scopes", "permissions", "notes"]
DETECT_OFFLINE_AFTER_S = 600  # heartbeat가 10분 넘게 없으면 detected=OFFLINE (사람 상태는 그대로 둠)


class AgentError(ValueError):
    pass


class AgentRegistry:
    def __init__(self, state_dir: Path):
        self.root = Path(state_dir) / "agents"
        (self.root / "sessions").mkdir(parents=True, exist_ok=True)

    # ------------------------------------------------------------------ 저장 도우미
    @contextlib.contextmanager
    def _lock(self, agent_id: str) -> Iterator[None]:
        with open(self.root / f".{agent_id}.lock", "a+") as fh:
            fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(fh.fileno(), fcntl.LOCK_UN)

    def _path(self, agent_id: str) -> Path:
        if not AGENT_ID_RE.match(agent_id or ""):
            raise AgentError(f"invalid agent id {agent_id!r} (use e.g. claude-01)")
        return self.root / f"{agent_id}.json"

    def _event(self, agent_id: str, ev: Dict[str, Any]) -> None:
        line = json.dumps({"ts": now_iso(), **ev}, ensure_ascii=False, sort_keys=True) + "\n"
        fd = os.open(self.root / f"{agent_id}.events.jsonl", os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
        try:
            os.write(fd, line.encode())
            os.fsync(fd)
        finally:
            os.close(fd)

    @staticmethod
    def _no_secrets(fields: Dict[str, Any]) -> None:
        # 자유 입력에 토큰·키가 섞여 들어오는 실수를 막는다(등록부는 공유되므로 한 번 들어가면 퍼진다).
        hits = find_secrets(json.dumps(fields, ensure_ascii=False))
        if hits:
            raise AgentError(f"refusing to store secret-like values in agent registry: {hits[:2]}")

    def load(self, agent_id: str) -> Dict[str, Any]:
        p = self._path(agent_id)
        if not p.exists():
            raise AgentError(f"unknown agent {agent_id}")
        return json.loads(p.read_text())

    def events(self, agent_id: str) -> List[Dict[str, Any]]:
        p = self.root / f"{agent_id}.events.jsonl"
        out = []
        for line in (p.read_text().splitlines() if p.exists() else []):
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                continue
        return out

    def list(self) -> List[Dict[str, Any]]:
        return [self.with_detected(json.loads(p.read_text())) for p in sorted(self.root.glob("*.json"))]

    # ------------------------------------------------------------------ 등록·프로필
    def register(self, agent_id: str, name: str, provider: str, client: str, model: str = "UNKNOWN",
                 effort: str = "UNKNOWN", worktree: str = "", branch: str = "", scopes: Optional[List[str]] = None,
                 permissions: Optional[List[str]] = None, notes: str = "") -> Dict[str, Any]:
        fields = {"name": name, "provider": provider, "client": client, "model": model or "UNKNOWN",
                  "effort": effort or "UNKNOWN", "worktree": worktree, "branch": branch, "scopes": scopes or [],
                  "permissions": permissions or [], "notes": notes}
        self._no_secrets(fields)
        p = self._path(agent_id)
        with self._lock(agent_id):
            if p.exists():
                raise AgentError(f"agent {agent_id} already registered")
            rec = {"agent_id": agent_id, **fields,
                   "model_source": "unknown" if fields["model"] == "UNKNOWN" else "manual",
                   "effort_source": "unknown" if fields["effort"] == "UNKNOWN" else "manual",
                   "manual_status": "AVAILABLE", "status_reason": "", "status_source": "manual",
                   "current_session": None, "current_task": None, "last_activity": None,
                   "usage": {"remaining": "UNKNOWN", "source": "unknown"},
                   "registered_at": now_iso(), "revision": 1}
            atomic_write_json(p, rec)
            self._event(agent_id, {"type": "register", "fields": fields})
            return rec

    def update_profile(self, agent_id: str, changes: Dict[str, Any], source: str = "manual") -> Dict[str, Any]:
        """모델·강도·worktree 등 변경. Agent ID는 그대로이고, 이전 값은 이벤트 이력에 남는다."""
        bad = set(changes) - set(PROFILE_FIELDS)
        if bad:
            raise AgentError(f"not updatable: {sorted(bad)}")
        self._no_secrets(changes)
        with self._lock(agent_id):
            rec = self.load(agent_id)
            before = {k: rec.get(k) for k in changes}
            rec.update(changes)
            for k in ("model", "effort"):
                if k in changes:
                    rec[f"{k}_source"] = "unknown" if changes[k] in ("", None, "UNKNOWN") else source
                    rec[k] = changes[k] or "UNKNOWN"
            rec["revision"] += 1
            atomic_write_json(self._path(agent_id), rec)
            self._event(agent_id, {"type": "profile", "before": before, "after": changes, "source": source})
            return rec

    # ------------------------------------------------------------------ 세션
    def _start_session_locked(self, agent_id: str, model: Optional[str] = None, effort: Optional[str] = None,
                              source: str = "manual", external_key: Optional[str] = None,
                              worktree: str = "", branch: str = "") -> Dict[str, Any]:
        """per-agent 잠금 안에서만 호출: 이전 활성 세션을 superseded로 닫고 새 세션을 생성한다."""
        rec = self.load(agent_id)
        prev = rec.get("current_session")
        if prev:
            self._end(prev, "superseded_by_new_session")
        sid = f"{agent_id}-{_dt.datetime.now().strftime('%Y%m%dT%H%M%S')}-{uuid.uuid4().hex[:6]}"
        sess = {"session_id": sid, "agent_id": agent_id, "model": model or rec.get("model", "UNKNOWN"),
                "effort": effort or rec.get("effort", "UNKNOWN"),
                "model_source": source if model else rec.get("model_source", "unknown"),
                "started_at": now_iso(), "ended_at": None, "end_reason": None, "last_heartbeat": now_iso(),
                # 외부(클라이언트) 세션 ID의 해시: 같은 채팅 세션의 재호출인지 판별용. 원문은 저장하지 않는다.
                "external_key": external_key, "worktree": worktree, "branch": branch}
        write_new_file_atomic(self.root / "sessions" / f"{sid}.json", json.dumps(sess, indent=1, ensure_ascii=False))
        rec.update(current_session=sid, manual_status="RUNNING", status_source="manual", last_activity=now_iso())
        rec["revision"] += 1
        atomic_write_json(self._path(agent_id), rec)
        self._event(agent_id, {"type": "session_start", "session_id": sid, "model": sess["model"], "effort": sess["effort"],
                               "superseded": prev})
        return sess

    def start_session(self, agent_id: str, model: Optional[str] = None, effort: Optional[str] = None,
                      source: str = "manual", external_key: Optional[str] = None,
                      worktree: str = "", branch: str = "") -> Dict[str, Any]:
        """새 실행 세션을 시작한다. 같은 에이전트의 이전 활성 세션은 'superseded'로 끝낸다(동시 2세션 방지)."""
        with self._lock(agent_id):
            return self._start_session_locked(agent_id, model=model, effort=effort, source=source,
                                              external_key=external_key, worktree=worktree, branch=branch)

    def acquire_session(self, agent_id: str, *, model: Optional[str] = None, effort: Optional[str] = None,
                        source: str = "auto", external_key: Optional[str] = None,
                        worktree: str = "", branch: str = "", force_new_session: bool = False) -> Dict[str, Any]:
        """세션 중복 감지·재사용·신규 생성을 단일 per-agent 잠금(flock) 안에서 원자적으로 수행한다.
        왜: 기존 startup.start()는 잠금 밖에서 current_session을 확인하고 start_session()을 불러,
        두 창이 동시에 start를 부르면 둘 다 OK를 받고 한쪽 세션만 살아남는 경쟁 상태가 발생했다(M1.3 수정).
        데이터 흐름: _lock(agent_id) → 현재 세션/heartbeat 검사 → 재사용 or DUPLICATE_SESSION 반환 or 신규 세션 저장.
        한계: 같은 OS 계정·같은 상태 디렉터리 안의 협조적 잠금이며 외부 클라이언트의 세션 키 위조는 막지 못한다."""
        with self._lock(agent_id):
            rec = self.load(agent_id)
            cur = rec.get("current_session")
            if cur:
                try:
                    s = self.session(cur)
                except AgentError:
                    s = None
                if s is not None and not s.get("ended_at"):
                    same = bool(external_key) and s.get("external_key") == external_key
                    age = (_dt.datetime.now().astimezone() - _dt.datetime.fromisoformat(s["last_heartbeat"])).total_seconds()
                    if same:
                        s["last_heartbeat"] = now_iso()
                        atomic_write_json(self.root / "sessions" / f"{cur}.json", s)
                        rec["last_activity"] = s["last_heartbeat"]
                        atomic_write_json(self._path(agent_id), rec)
                        return {"status": "OK", "action": "reused", "session": s}
                    if age < DETECT_OFFLINE_AFTER_S and not force_new_session:
                        return {"status": "DUPLICATE_SESSION", "active_session": cur, "heartbeat_age_s": round(age, 1)}
            sess = self._start_session_locked(agent_id, model=model, effort=effort, source=source,
                                              external_key=external_key, worktree=worktree, branch=branch)
            return {"status": "OK", "action": "started" if not cur else "started (previous superseded)", "session": sess}

    def _end(self, session_id: str, reason: str) -> None:
        p = self.root / "sessions" / f"{session_id}.json"
        if not p.exists():
            return
        s = json.loads(p.read_text())
        if s.get("ended_at"):
            return
        s.update(ended_at=now_iso(), end_reason=reason)
        atomic_write_json(p, s)

    def end_session(self, session_id: str, reason: str, status: str = "AVAILABLE") -> None:
        s = self.session(session_id)
        with self._lock(s["agent_id"]):
            self._end(session_id, reason)
            rec = self.load(s["agent_id"])
            if rec.get("current_session") == session_id:
                rec.update(current_session=None, manual_status=status, status_reason=reason, last_activity=now_iso())
                rec["revision"] += 1
                atomic_write_json(self._path(s["agent_id"]), rec)
            self._event(s["agent_id"], {"type": "session_end", "session_id": session_id, "reason": reason})

    def session(self, session_id: str) -> Dict[str, Any]:
        p = self.root / "sessions" / f"{session_id}.json"
        if not p.exists():
            raise AgentError(f"unknown session {session_id}")
        return json.loads(p.read_text())

    def session_active(self, session_id: str) -> bool:
        try:
            s = self.session(session_id)
        except AgentError:
            return False
        if s.get("ended_at"):
            return False
        return self.load(s["agent_id"]).get("current_session") == session_id

    def heartbeat(self, session_id: str, task_id: Optional[str] = None) -> None:
        s0 = self.session(session_id)
        with self._lock(s0["agent_id"]):
            s = self.session(session_id)
            rec = self.load(s["agent_id"])
            if s.get("ended_at") or rec.get("current_session") != session_id:
                raise AgentError(f"session {session_id} is not the agent's active session")
            s["last_heartbeat"] = now_iso()
            atomic_write_json(self.root / "sessions" / f"{session_id}.json", s)
            rec["last_activity"] = s["last_heartbeat"]
            if task_id is not None:
                rec["current_task"] = task_id
            atomic_write_json(self._path(s["agent_id"]), rec)

    # ------------------------------------------------------------------ 상태
    def set_status(self, agent_id: str, status: str, reason: str = "", source: str = "manual",
                   usage_remaining: Optional[str] = None) -> Dict[str, Any]:
        if status not in STATUSES:
            raise AgentError(f"status must be one of {STATUSES}")
        self._no_secrets({"reason": reason, "usage": usage_remaining})
        with self._lock(agent_id):
            rec = self.load(agent_id)
            rec.update(manual_status=status, status_reason=reason, status_source=source)
            if usage_remaining is not None:
                # 사람이 본 값만 기록한다. 자동 측정이 아니면 source=manual로 남겨 추정과 측정을 구분한다.
                rec["usage"] = {"remaining": usage_remaining, "source": source, "recorded_at": now_iso()}
            rec["revision"] += 1
            atomic_write_json(self._path(agent_id), rec)
            self._event(agent_id, {"type": "status", "status": status, "reason": reason, "source": source})
            return rec

    def with_detected(self, rec: Dict[str, Any]) -> Dict[str, Any]:
        """heartbeat 기반 감지 상태를 덧붙인다. 활성 세션 heartbeat가 없으면 UNKNOWN(자동 감지 불가)."""
        r = dict(rec)
        sid = rec.get("current_session")
        if not sid:
            r["detected_status"] = "UNKNOWN"
            return r
        try:
            hb = _dt.datetime.fromisoformat(self.session(sid)["last_heartbeat"])
        except (AgentError, KeyError, ValueError):
            r["detected_status"] = "UNKNOWN"
            return r
        age = (_dt.datetime.now().astimezone() - hb).total_seconds()
        r["detected_status"] = "RUNNING" if age < DETECT_OFFLINE_AFTER_S else "OFFLINE"
        r["heartbeat_age_s"] = round(age, 1)
        return r

    def provenance(self, agent_id: str, session_id: Optional[str]) -> Dict[str, Any]:
        """증거·작업 이력에 남길 출처 정보(에이전트·세션·모델·강도). 값이 없으면 UNKNOWN."""
        out = {"agent_id": agent_id, "session_id": session_id or "UNKNOWN", "model": "UNKNOWN", "effort": "UNKNOWN"}
        try:
            rec = self.load(agent_id)
            out.update(model=rec.get("model", "UNKNOWN"), effort=rec.get("effort", "UNKNOWN"))
        except AgentError:
            out["agent_registered"] = False
        if session_id:
            try:
                s = self.session(session_id)
                out.update(model=s.get("model", "UNKNOWN"), effort=s.get("effort", "UNKNOWN"),
                           session_active=self.session_active(session_id))
            except AgentError:
                out["session_known"] = False
        return out
