"""증거 수집기(Evidence Collector)와 검증기(Verifier).

이 모듈이 하는 일
  "에이전트가 시험했다고 말함(Agent Claim)"과 "하네스가 직접 실행해 결과를 남김(Verified Result)"을 구분한다.
  - Evidence.run    : 작업(Task)에 미리 선언된 시험 명령만 셸 없이 실행하고, 종료 코드·로그·해시·Git 상태를 기록한다.
  - Evidence.attach : 이미 있는 산출물(벤치 결과 등)이나 단순 주장을 기록한다. 기본 attestation은 agent_claim이라
                      그것만으로는 절대 VERIFIED가 되지 않는다.
  - verify          : 작업의 완료 기준(criterion)마다 최신 증거를 판정한다.

증거 레코드 (tasks/<id>/evidence/<evidence_id>.json, 한 번 쓰면 덮어쓰지 않음)
  evidence_id, kind(command|artifact|claim), criteria[], level, attestation, status(PASS|FAIL|SKIP|BLOCKED|ERROR),
  exit_code, command{id, argv, cwd, policy}, owner_epoch, ownership_ok, git{head, branch, scope_fingerprint},
  env{...}, artifacts[{ref, path, sha256, bytes}], note

판정 (verdict) — 위에 있는 문제가 먼저 보고된다
  INVALID            로그·산출물이 없어졌거나 내용(해시)이 바뀜, 또는 실행 도중 작업 소유권이 바뀜
  UNVERIFIED         증거 없음 / 기준이 요구하는 attestation이 아님(예: agent_claim)
  FAILED             최신 증거가 FAIL/ERROR (실패 기록은 지우지 않고 그대로 보여준다)
  BLOCKED            기준 자체가 차단됨(blocked_by, 예: 실차 없음) 또는 정책상 실행되지 않음
  INSUFFICIENT_LEVEL 검증 수준이 기준이 허용한 범주가 아님(예: unit 결과로 gazebo 기준을 채우려 함)
  STALE              증거를 만든 뒤 범위(scope) 또는 의존 경로(dependency_paths)의 내용이 바뀜
  EXPIRED            max_age_hours보다 오래된 증거
  EXPECTATION_NOT_MET 종료 코드는 0이지만 로그에 기준이 요구한 문자열(expect_log_regex)이 없음
                      → "exit 0 = 기능 충족"으로 보지 않기 위한 장치. 실제 요구사항 문구는 사람이 기준에 써야 한다.
  VERIFIED           위 문제가 하나도 없음
한계: 해시와 정책 검사는 하네스를 거친 기록의 무결성을 보여줄 뿐, 운영체제 수준 접근 제어가 아니다. 같은 사용자 권한의
프로세스는 상태 디렉터리를 직접 수정할 수 있다. 하네스의 VERIFIED는 실차 주행 안전 승인이 아니다.
"""
from __future__ import annotations

import datetime as _dt
import hashlib
import json
import os
import platform
import re
import socket
import subprocess
import time
import uuid
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .common import (ATTESTATIONS, LEVELS, git, git_branch, git_head, git_status, now_iso, path_in_prefixes, redact,
                     sha256_file, write_new_file_atomic)
from .policy import check_command
from .agents import AgentRegistry
from .state import HarnessError, OwnershipError, Registry

# 증거에 남길 환경 변수(ROS 미들웨어 구성 재현에 필요한 것만). 토큰류는 여기 없으므로 기록되지 않는다.
ENV_KEYS = ("ROS_DISTRO", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "PYTHONNOUSERSITE")


def command_fingerprint(cmd: Dict[str, Any]) -> str:
    """선언된 시험 명령 계약(argv·cwd·env·level·criteria)을 정규화한 SHA-256 지문.
    왜 필요한가: 같은 command id의 argv나 환경 변수를 바꾼 뒤에도 예전 PASS 증거가 그대로 VERIFIED로
    재사용되는 결함을 막기 위해, 소스 지문과 별개로 '무엇을 어떤 조건으로 실행했는지'를 고정한다(M1.3 수정)."""
    canonical = {
        "id": cmd.get("id", ""),
        "argv": list(cmd.get("argv") or []),
        "cwd": cmd.get("cwd", "."),
        "env": {str(k): str(v) for k, v in sorted((cmd.get("env") or {}).items())},
        "level": cmd.get("level", "unit"),
        "criteria": sorted(cmd.get("criteria") or []),
    }
    return hashlib.sha256(json.dumps(canonical, sort_keys=True, ensure_ascii=False).encode()).hexdigest()


def scope_fingerprint(repo: Path, scope_paths: List[str], output_paths: Optional[List[str]] = None,
                      dependency_paths: Optional[List[str]] = None) -> str:
    """작업 범위의 '현재 내용'을 하나의 SHA-256 값으로 요약한다.

    포함: HEAD 커밋 + (scope ∪ dependency) 경로의 `git diff HEAD` + 그 안의 미추적 파일 내용 해시.
    제외: output_paths (시험이 스스로 쓰는 결과 폴더 — 포함하면 시험을 돌리는 순간 증거가 STALE이 된다).
    왜 dependency_paths가 필요한가: 코드가 그대로여도 설정 YAML·package.xml·공용 라이브러리가 바뀌면
    이전 시험 결과는 더 이상 현재 상태를 대표하지 않는다. 작업이 의존하는 경로를 명시하면 그 변경도 STALE로 잡는다.
    한계: 시스템 패키지·환경 변수·하드웨어 변화는 포함하지 않는다(env는 증거에 별도 기록).
    """
    output_paths = output_paths or []
    paths = list(scope_paths) + list(dependency_paths or [])
    h = hashlib.sha256()
    head = git_head(repo)
    h.update((head or "nohead").encode())
    rc, diff = git(repo, ["diff", "HEAD", "--no-color", "--", *paths, *[f":(exclude){o}" for o in output_paths]], timeout=60)
    if rc != 0:
        raise HarnessError(f"failed to compute git diff for scope_fingerprint: {diff[:200]}")
    h.update(diff.encode())
    st = git_status(repo)
    for rel in sorted(st):
        if st[rel] == "??" and path_in_prefixes(rel, paths) and not path_in_prefixes(rel, output_paths):
            p = repo / rel
            if p.is_file() and "__pycache__" not in rel and not rel.endswith(".pyc"):
                h.update(rel.encode())
                try:
                    h.update(sha256_file(p).encode())
                except OSError as e:
                    raise HarnessError(f"failed to hash untracked file {rel}: {e}")
    return h.hexdigest()


def _task_fp(repo: Path, task: Dict[str, Any]) -> str:
    return scope_fingerprint(repo, task["scope_paths"], task.get("output_paths"), task.get("dependency_paths"))


def _env_summary() -> Dict[str, Any]:
    e = {k: os.environ.get(k) for k in ENV_KEYS if os.environ.get(k) is not None}
    e.update({"host": socket.gethostname(), "machine": platform.machine(), "python": platform.python_version()})
    return e


def _norm_wt(path_val: Any) -> Optional[str]:
    return str(Path(path_val).resolve()) if path_val else None


class Evidence:
    """한 저장소(repo)와 레지스트리(reg)에 대한 증거 기록기. 상태는 파일에만 있고 객체는 가볍다."""

    def __init__(self, reg: Registry, repo: Path, *, profile=None):
        self.reg = reg
        self.repo = Path(repo)
        self.profile = profile

    # ---------------------------------------------------------------- 경로 표기
    # 절대 경로를 저장하면 다른 PC·다른 작업트리에서 증거를 열 수 없다(환경 독립 원칙, AGENTS §15).
    # 그래서 "상태 디렉터리 기준(ref=state)" 또는 "저장소 기준(ref=repo)" 상대 경로로 저장하고, 읽을 때 되돌린다.
    def _ref(self, p: Path) -> Dict[str, str]:
        p = p.resolve()
        for ref, base in (("state", self.reg.root.resolve()), ("repo", self.repo.resolve())):
            try:
                return {"ref": ref, "path": str(p.relative_to(base))}
            except ValueError:
                continue
        return {"ref": "abs", "path": str(p)}

    def resolve(self, art: Dict[str, Any]) -> Path:
        ref = art.get("ref", "abs")
        if ref == "state":
            return self.reg.root / art["path"]
        if ref == "repo":
            return self.repo / art["path"]
        return Path(art["path"])

    # ---------------------------------------------------------------- 저장
    def _save(self, task_id: str, rec: Dict[str, Any]) -> Dict[str, Any]:
        # tmp 파일에 끝까지 쓰고 fsync 후 link: 프로세스가 강제 종료돼도 "반쯤 쓴 증거 파일"이 남지 않고,
        # 같은 이름이 이미 있으면 실패하므로 기존 증거를 덮어쓰지도 않는다.
        # completed_ns는 동일 초 안의 동시 실행에서도 실제 완료 순서를 보존하기 위한 단조·나노초 타임스탬프다.
        rec.setdefault("completed_ns", time.time_ns())
        path = self.reg.task_dir(task_id) / "evidence" / f"{rec['evidence_id']}.json"
        write_new_file_atomic(path, json.dumps(rec, indent=1, ensure_ascii=False, sort_keys=True) + "\n")
        self.reg._append_event(task_id, {"ts": now_iso(), "agent": rec.get("agent"), "type": "evidence",
                                         "detail": {"evidence_id": rec["evidence_id"], "kind": rec["kind"],
                                                    "status": rec["status"], "criteria": rec["criteria"]}})
        return rec

    def _base(self, task: Dict[str, Any], agent: str, kind: str, criteria: List[str], level: str, attestation: str,
              session: Optional[str] = None) -> Dict[str, Any]:
        if level not in LEVELS:
            raise HarnessError(f"unknown level {level}; use one of {LEVELS}")
        if attestation not in ATTESTATIONS:
            raise HarnessError(f"unknown attestation {attestation}")
        unknown = set(criteria) - {c["id"] for c in task.get("criteria", [])}
        if unknown:
            raise HarnessError(f"unknown criteria {sorted(unknown)}")
        repo_resolved = self.repo.resolve()
        return {
            "evidence_id": time.strftime("%Y%m%dT%H%M%S") + "-" + uuid.uuid4().hex[:6],
            "task_id": task["task_id"], "agent": agent, "kind": kind, "criteria": criteria, "level": level,
            "attestation": attestation, "recorded_at": now_iso(), "owner_epoch": task.get("lease_epoch", 1),
            "git": {"head": git_head(repo_resolved), "branch": git_branch(repo_resolved),
                    "worktree": str(repo_resolved), "scope_fingerprint": _task_fp(repo_resolved, task)},
            "env": _env_summary(),
            # 출처(provenance): 어떤 에이전트·세션·모델·추론 강도로 만든 증거인지. 모르면 UNKNOWN(추정하지 않음).
            "provenance": AgentRegistry(self.reg.root).provenance(agent, session),
        }

    # ---------------------------------------------------------------- 실행형 증거
    def run(self, task_id: str, agent: str, command_id: str, session: Optional[str] = None) -> Dict[str, Any]:
        # 소유자 + 활성 Lease + 일치하는 세션만 시험 증거를 만들 수 있다(M1.3: 해제된 Lease 차단).
        # 실행 시작 시점의 lease_epoch와 scope_fingerprint를 기억했다가 끝난 뒤 다시 확인한다(takeover·실행 중 소스 변동 감지).
        task = self.reg.check_owner(task_id, agent, session=session, require_active_lease=True)
        expected_wt = _norm_wt(task.get("worktree"))
        if expected_wt and expected_wt != str(self.repo.resolve()):
            raise HarnessError(f"worktree mismatch: evidence run in {self.repo.resolve()}, expected {expected_wt}")
        epoch = task.get("lease_epoch", 1)
        cmd = next((c for c in task.get("test_commands", []) if c.get("id") == command_id), None)
        if cmd is None:
            raise HarnessError(f"command {command_id} is not declared in task.test_commands")
        argv = list(cmd["argv"])
        # 시험과 재시도는 프로파일 진입점의 직렬화 범위에서 독립 실행으로 기록한다.
        rules = self.profile.data["command_rules"] if self.profile else None
        if self.profile:
            limit = self.profile.data["verification"]["retry_limit"]
            previous = sum((r.get("command") or {}).get("fingerprint") == command_fingerprint(cmd)
                           for r in self.records(task_id))
            if previous >= 1 + limit:
                raise HarnessError("프로파일 시험 재시도 상한을 넘었습니다")
        verdict = check_command(argv, task.get("approvals", []), project_rules=rules)
        rec = self._base(task, agent, "command", cmd.get("criteria", []), cmd.get("level", "unit"), "harness_run", session)
        rec["command"] = {
            "id": command_id,
            "argv": argv,
            "cwd": cmd.get("cwd", "."),
            "env": {str(k): str(v) for k, v in sorted((cmd.get("env") or {}).items())},
            "fingerprint": command_fingerprint(cmd),
            "policy": verdict,
        }
        if verdict["decision"] != "ALLOW":
            # 실행하지 않았다는 사실도 증거로 남긴다(BLOCKED). 차단을 조용히 건너뛰면 "시험 안 함"이 사라진다.
            rec.update({"status": "BLOCKED", "exit_code": None, "duration_s": 0.0, "artifacts": [],
                        "ownership_ok": True, "scope_changed_during_run": False, "note": verdict["reason"]})
            return self._save(task_id, rec)
        cwd = (self.repo / cmd.get("cwd", ".")).resolve()
        if cwd != self.repo.resolve() and self.repo.resolve() not in cwd.parents:
            raise HarnessError("command cwd must stay inside the repository")
        env = dict(os.environ)
        env.update({k: str(v) for k, v in (cmd.get("env") or {}).items()})
        log_path = self.reg.task_dir(task_id) / "logs" / f"{rec['evidence_id']}_{command_id}.log"
        t0 = time.monotonic()
        rec["started_at"] = now_iso()
        try:
            options = {}
            if self.profile:
                from .write_sandbox import restrict
                # H1~H3의 실행형 증거는 검토된 로컬 Git 검사 한 가지로 좁힌다.
                if argv != ["git", "diff", "--check"]:
                    raise HarnessError("프로파일에서 등록되지 않은 실행형 증거 명령입니다")
                argv = ["/usr/bin/git", "-c", "core.fsmonitor=false", "diff", "--no-ext-diff", "--check"]
                env = {"PATH": "/usr/bin:/bin", "LANG": "C", "GIT_CONFIG_NOSYSTEM": "1",
                       "GIT_CONFIG_GLOBAL": "/dev/null", "GIT_TERMINAL_PROMPT": "0"}
                roots = [self.profile.roots[k] for k in ("build", "cache", "runtime")]
                options["preexec_fn"] = lambda: restrict(roots)
            p = subprocess.run(argv, cwd=cwd, env=env, capture_output=True, text=True,
                               timeout=float(cmd.get("timeout_s", 600)), **options)
            code, out, err = p.returncode, p.stdout, p.stderr
        except subprocess.TimeoutExpired as e:
            code, out, err = None, (e.stdout or "") if isinstance(e.stdout, str) else "", "TIMEOUT"
        except (OSError, subprocess.SubprocessError) as e:
            code, out, err = None, "", f"OSError: {e}"
        rec["duration_s"] = round(time.monotonic() - t0, 3)
        text, nred = redact(f"$ {' '.join(argv)}\n[cwd {cmd.get('cwd', '.')}]\n--- stdout ---\n{out}\n--- stderr ---\n{err}\n[exit {code}]\n")
        write_new_file_atomic(log_path, text)
        try:
            self.reg.check_owner(task_id, agent, epoch, session=session, require_active_lease=True)
            own_ok, note = True, cmd.get("note", "")
        except OwnershipError as e:
            own_ok, note = False, f"ownership changed during run: {e}"
        # 실행 전후 지문 비교: 시험 도중 소스/의존 파일이 바뀌면 그 실행은 일관된 스냅샷을 대표하지 못한다.
        try:
            fp_after = _task_fp(self.repo.resolve(), task)
            scope_changed = fp_after != rec["git"]["scope_fingerprint"]
        except HarnessError as e:
            fp_after = None
            scope_changed = True
            note = (note + "; " if note else "") + f"post-run fingerprint failed: {e}"
        rec.update({
            "exit_code": code,
            "status": ("PASS" if code == 0 else ("ERROR" if code is None else "FAIL")) if own_ok else "ERROR",
            "ownership_ok": own_ok,
            "scope_fingerprint_after": fp_after,
            "scope_changed_during_run": scope_changed,
            "artifacts": [self._ref(log_path) | {"sha256": sha256_file(log_path), "bytes": log_path.stat().st_size, "redactions": nred}],
            "note": note,
        })
        return self._save(task_id, rec)

    # ---------------------------------------------------------------- 첨부형 증거
    def attach(self, task_id: str, agent: str, paths: List[str], criteria: List[str], level: str, status: str,
               attestation: str = "agent_claim", note: str = "", session: Optional[str] = None,
               review_scope: str = "", review_basis: str = "") -> Dict[str, Any]:
        # 독립 리뷰어(independent_review)나 사용자 관찰(user_observed)은 구현 소유자가 아니어도 기록할 수 있다.
        # 그 외(agent_claim)는 활성 Lease를 가진 소유자만 — 남의 작업에 주장을 끼워 넣지 못하게 한다.
        task = self.reg.load(task_id)
        if attestation not in ("independent_review", "user_observed"):
            task = self.reg.check_owner(task_id, agent, session=session, require_active_lease=True)
        independence = None
        if attestation == "independent_review":
            independence = self._independence(task, agent, session, review_scope, review_basis)
        if status not in ("PASS", "FAIL", "SKIP", "BLOCKED"):
            raise HarnessError("status must be PASS/FAIL/SKIP/BLOCKED")
        rec = self._base(task, agent, "artifact" if paths else "claim", criteria, level, attestation, session)
        if independence is not None:
            rec["independence"] = independence
        arts = []
        for p in paths:
            fp = (self.repo / p) if not os.path.isabs(p) else Path(p)
            if not fp.is_file():
                raise HarnessError(f"artifact not found: {p}")
            arts.append(self._ref(fp) | {"sha256": sha256_file(fp), "bytes": fp.stat().st_size})
        rec.update({"status": status, "exit_code": None, "artifacts": arts, "ownership_ok": True, "note": note})
        return self._save(task_id, rec)

    def _independence(self, task: Dict[str, Any], reviewer: str, session: Optional[str], scope: str, basis: str) -> Dict[str, Any]:
        """독립 검토 조건 (M1.3 역할 분리 반영).
        왜 owner_history를 role별로 나누는가: 전용 독립 검토 작업(모든 기준이 independent_review)을 검토자가
        인수(takeover)하면 기존에는 곧바로 owner_history에 들어가 자기 검토로 거부되는 모순이 있었다.
        이제 implementer 역할(생성자·구현 소유자·harness_run 실행자)과 reviewer 역할을 분리해:
        (1) 구현·시험 실행에 참여한 에이전트/세션은 여전히 독립 검토를 제출할 수 없고,
        (2) 검토 전용 역할(role='reviewer')로 인수한 독립 검토자는 검토 증거를 제출할 수 있으며,
        (3) 검토자 세션이 Agent Registry에 등록돼 있으면 소유 Agent 일치와 활성 상태를 함께 검증한다."""
        if not scope.strip() or not basis.strip():
            raise HarnessError("independent_review requires --review-scope and --review-basis")
        if not session:
            raise HarnessError("independent_review requires the reviewer's session id")
        recs = self.records(task["task_id"])
        implementers = {
            h.get("agent") for h in task.get("owner_history", [])
            if h.get("role", "implementer") != "reviewer"
        } | {task.get("created_by")}
        if task.get("owner_role", "implementer") != "reviewer":
            implementers.add(task.get("owner"))
        runners = {r.get("agent") for r in recs if r.get("attestation") == "harness_run"}
        impl_sessions = {
            h.get("session") for h in task.get("owner_history", [])
            if h.get("role", "implementer") != "reviewer"
        } | {
            (r.get("provenance") or {}).get("session_id") for r in recs
            if r.get("attestation") != "independent_review"
        }
        implementers.discard(None)
        impl_sessions.discard(None)
        if reviewer in implementers | runners:
            raise HarnessError(f"{reviewer} implemented or ran tests for this task; self-review is not independent")
        if session in impl_sessions:
            raise HarnessError("reviewer session was used to implement/test this task")

        reg = AgentRegistry(self.reg.root)
        warnings: List[str] = []
        try:
            sess_rec = reg.session(session)
        except ValueError:
            sess_rec = None
        if sess_rec is not None:
            if sess_rec.get("agent_id") != reviewer:
                raise HarnessError(f"reviewer session {session} belongs to {sess_rec.get('agent_id')}, not {reviewer}")
            if not reg.session_active(session):
                raise HarnessError(f"reviewer session {session} is not active (ended or superseded)")
        else:
            warnings.append("reviewer_session_unregistered")

        rev_model = reg.provenance(reviewer, session).get("model", "UNKNOWN")
        impl_models = {(r.get("provenance") or {}).get("model") for r in recs if r.get("attestation") != "independent_review"} - {None}
        if rev_model != "UNKNOWN" and rev_model in impl_models:
            warnings.append("same_model")
        if rev_model == "UNKNOWN":
            warnings.append("reviewer_model_unknown")
        return {"ok": True, "reviewer": reviewer, "reviewer_session": session, "reviewer_model": rev_model,
                "implementers": sorted(x for x in implementers | runners if x), "implementer_models": sorted(impl_models),
                "scope": scope, "basis": basis, "warnings": warnings}

    def records(self, task_id: str) -> List[Dict[str, Any]]:
        d = self.reg.task_dir(task_id) / "evidence"
        if not d.exists():
            return []
        loaded = [json.loads(p.read_text()) for p in d.glob("*.json")]
        return sorted(loaded, key=lambda r: (int(r.get("completed_ns") or 0), r.get("recorded_at", ""), r["evidence_id"]))


def _command_matches_contract(r: Dict[str, Any], task: Optional[Dict[str, Any]]) -> Tuple[bool, str]:
    """실행형 증거가 현재 task.test_commands의 명령 계약(argv·cwd·env·level·criteria)과 일치하는지 확인한다."""
    if r.get("kind") != "command" or task is None:
        return True, ""
    cmd_rec = r.get("command") or {}
    cid = cmd_rec.get("id")
    cur_cmd = next((x for x in task.get("test_commands", []) if x.get("id") == cid), None)
    if cur_cmd is None:
        return False, f"declared command {cid!r} no longer exists in task.test_commands"
    cur_fp = command_fingerprint(cur_cmd)
    rec_fp = cmd_rec.get("fingerprint")
    if rec_fp is not None:
        if rec_fp != cur_fp:
            return False, f"declared command contract for {cid!r} changed since this evidence"
        return True, ""
    # 구버전(fingerprint 없음) 증거 호환: argv와 cwd만이라도 현재 선언과 대조한다.
    if list(cmd_rec.get("argv") or []) != list(cur_cmd.get("argv") or []) or cmd_rec.get("cwd", ".") != cur_cmd.get("cwd", "."):
        return False, f"declared command argv/cwd for {cid!r} changed since this evidence"
    return True, ""


def _judge(ev: Evidence, r: Dict[str, Any], c: Dict[str, Any], current_fp: str, task: Optional[Dict[str, Any]] = None) -> Dict[str, str]:
    """증거 하나를 기준 하나에 대해 판정한다. 반환: {verdict, reason}."""
    accept = set(c.get("accept_levels") or LEVELS)
    need_att = set(c.get("accept_attestations") or ["harness_run"])
    for a in r.get("artifacts", []):
        p = ev.resolve(a)
        try:
            ok = p.is_file() and sha256_file(p) == a["sha256"]
        except OSError:
            ok = False
        if not ok:
            return {"verdict": "INVALID", "reason": f"artifact missing, unreadable, or modified: {a['path']}"}
    if not r.get("ownership_ok", True):
        return {"verdict": "INVALID", "reason": r.get("note", "ownership changed during run")}
    if r["attestation"] == "independent_review" and not (r.get("independence") or {}).get("ok"):
        return {"verdict": "UNVERIFIED", "reason": "independent_review without independence record"}
    if r["attestation"] not in need_att:
        return {"verdict": "UNVERIFIED", "reason": f"attestation {r['attestation']} not accepted ({sorted(need_att)})"}
    if r["status"] in ("FAIL", "ERROR"):
        return {"verdict": "FAILED", "reason": f"status {r['status']}" + (f": {r.get('note')}" if r.get("note") else "")}
    if r["status"] != "PASS":
        return {"verdict": r["status"], "reason": r.get("note", "")}
    if r["level"] not in accept:
        return {"verdict": "INSUFFICIENT_LEVEL", "reason": f"level {r['level']} not in {sorted(accept)}"}
    if r.get("scope_changed_during_run"):
        return {"verdict": "STALE", "reason": "scope/dependency content changed during command execution"}
    rec_wt = (r.get("git") or {}).get("worktree")
    if rec_wt and _norm_wt(rec_wt) != str(ev.repo.resolve()):
        return {"verdict": "STALE", "reason": f"evidence recorded in different worktree ({rec_wt})"}
    cmd_ok, cmd_reason = _command_matches_contract(r, task)
    if not cmd_ok:
        return {"verdict": "STALE", "reason": cmd_reason}
    if r["git"]["scope_fingerprint"] != current_fp:
        return {"verdict": "STALE", "reason": "scope/dependency content changed since this evidence"}
    if c.get("max_age_hours"):
        age_h = (_dt.datetime.now().astimezone() - _dt.datetime.fromisoformat(r["recorded_at"])).total_seconds() / 3600
        if age_h > float(c["max_age_hours"]):
            return {"verdict": "EXPIRED", "reason": f"evidence {age_h:.1f} h old > {c['max_age_hours']} h"}
    pats = c.get("expect_log_regex") or []
    if pats:
        try:
            logs = "".join(ev.resolve(a).read_text(errors="replace") for a in r.get("artifacts", []))
        except OSError as e:
            return {"verdict": "INVALID", "reason": f"unable to read evidence log: {e}"}
        missing = [p for p in pats if not re.search(p, logs, re.M)]
        if missing:
            return {"verdict": "EXPECTATION_NOT_MET", "reason": f"exit/status ok but log lacks {missing}"}
    return {"verdict": "VERIFIED", "reason": ""}


def verify(reg: Registry, repo: Path, task_id: str, agent: str, persist: bool = True) -> Dict[str, Any]:
    """모든 완료 기준을 판정하고 overall을 계산한다. overall=VERIFIED는 모든 기준이 VERIFIED일 때뿐이다."""
    repo_resolved = Path(repo).resolve()
    task = reg.load(task_id)
    expected_wt = _norm_wt(task.get("worktree"))
    if expected_wt and expected_wt != str(repo_resolved):
        return {
            "task_id": task_id,
            "checked_at": now_iso(),
            "checked_by": agent,
            "overall": "WORKTREE_MISMATCH",
            "expected_worktree": expected_wt,
            "repo": str(repo_resolved),
            "head": git_head(repo_resolved),
            "criteria": [],
            "persisted": False,
            "note": f"verify ran in {repo_resolved}, expected worktree {expected_wt}; refusing to judge/persist",
        }
    ev = Evidence(reg, repo_resolved)
    recs = ev.records(task_id)
    current_fp = _task_fp(repo_resolved, task)
    results = []
    for c in task.get("criteria", []):
        res: Dict[str, Any] = {"criterion": c["id"], "description": c.get("description", ""),
                               "accept_levels": sorted(set(c.get("accept_levels") or LEVELS))}
        rel = [r for r in recs if c["id"] in r.get("criteria", [])]
        res["evidence"] = [r["evidence_id"] for r in rel]
        if c.get("blocked_by"):
            res.update(verdict="BLOCKED", reason=c["blocked_by"])
        elif c.get("commands"):
            # 기준이 여러 시험 명령을 요구하면 "명령별 최신 증거"가 모두 VERIFIED여야 한다.
            sub = []
            for cid in c["commands"]:
                mine = [r for r in rel if r.get("command", {}).get("id") == cid]
                sub.append({"command": cid, **(_judge(ev, mine[-1], c, current_fp, task=task) if mine else
                                               {"verdict": "UNVERIFIED", "reason": "no evidence for this command"})})
            res["per_command"] = sub
            bad = [s for s in sub if s["verdict"] != "VERIFIED"]
            res.update(verdict=bad[0]["verdict"] if bad else "VERIFIED",
                       reason="; ".join(f"{s['command']}: {s['reason']}" for s in bad))
        elif not rel:
            res.update(verdict="UNVERIFIED", reason="no evidence recorded")
        else:
            res["latest"] = rel[-1]["evidence_id"]
            res.update(_judge(ev, rel[-1], c, current_fp, task=task))
            if res["verdict"] == "VERIFIED":
                res["level"] = rel[-1]["level"]
        results.append(res)
    overall = "VERIFIED" if results and all(r["verdict"] == "VERIFIED" for r in results) else (
        "NO_CRITERIA" if not results else "NOT_VERIFIED")
    report = {"task_id": task_id, "checked_at": now_iso(), "checked_by": agent, "overall": overall,
              "scope_fingerprint": current_fp, "head": git_head(repo_resolved),
              "repo": str(repo_resolved), "task_revision": task.get("revision"),
              "criteria": results,
              "note": "Harness verification is a development check; it is never robot motion-safety approval."}
    if persist:
        reg.set_internal(task_id, agent, "last_verification",
                         {k: report[k] for k in ("checked_at", "checked_by", "overall", "head",
                                                 "scope_fingerprint", "task_revision", "repo")} |
                         {"counts": {v: sum(1 for r in results if r["verdict"] == v) for v in {r['verdict'] for r in results}}},
                         "verify")
    return report
