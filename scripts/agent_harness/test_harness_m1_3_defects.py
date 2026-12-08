"""Agent Harness M1.3 결함 수정 회귀 시험 (Codex 독립 검토 11개 결함 + 경계 조건).

무엇을 검증하는가
  `harness-independent-review-20261125`에서 Codex가 재현한 11개 결함과 그 주변 경계 조건을 모두
  일회용 임시 Git 저장소·임시 상태 디렉터리에서 검증한다(네트워크·ROS·실차 미사용).

검증 범주 (verification level: unit)
  1. Lease·Session·Epoch·Fencing 무결성: 해제/만료 Lease의 실행·heartbeat 차단, 옛 세션·누락 세션 쓰기 차단,
     takeover 잠금 내부의 이전 세션 활성 여부 재검증.
  2. 인수 후 범위 중복 방지: 동일 에이전트가 만든 중첩 작업 중 하나를 다른 에이전트가 takeover할 때 ScopeConflict.
  3. 병렬 실행 동시성: 동시 `startup.start()`에서 단일 세션만 OK·나머지는 DUPLICATE_SESSION,
     동시 `IdentityStore.bind()`에서 바인딩 손실 0건.
  4. Evidence 지문 및 STALE 처리: 선언된 시험 명령 계약(argv/cwd/env) 변경 시 STALE, 실행 중 소스 변경 시 STALE,
     동일 초 완료 순서(`completed_ns`) 보존, 손상/누락 산출물 INVALID.
  5. DONE 전환 조건: Postflight BLOCKED 상태에서 done 거부(명시적 사용자 승인 예외 확인),
     캐시된 VERIFIED 뒤 소스 변경(실시간 STALE) 상태에서 done 거부.
  6. Worktree 검증 일관성: 다른 linked worktree에서의 snapshot/postflight/verify/evidence run 차단 및 오판 미저장.
  7. 이벤트 기록 및 Handoff 무결성: 첫 create 이벤트 누락 시 `recovered_missing_event` 감지,
     handoff.md 미존재·변조 시 release의 거짓 ready 방지, handoff 원자적 게시 및 메타데이터 기록.
  8. 독립 검토자와 구현 소유자의 역할 분리: 전용 검토 작업 인수자의 independent_review 허용,
     구현자/생성자/시험 실행자의 자기 검토 및 reviewer 역할 사칭 차단, 비활성·타인 세션 검토 거부.

실행:
  python3 -B -m unittest -v scripts/agent_harness/test_harness_m1_3_defects.py
  python3 -B scripts/agent_harness/test_harness_m1_3_defects.py --verify-codex-probes
"""
from __future__ import annotations

import datetime as dt
import json
import multiprocessing as mp
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from hlib.agents import AgentRegistry  # noqa: E402
from hlib.evidence import Evidence, verify  # noqa: E402
from hlib.handoff import generate  # noqa: E402
from hlib.identity import IdentityStore  # noqa: E402
from hlib.postflight import postflight, take_snapshot  # noqa: E402
from hlib.startup import start  # noqa: E402
from hlib.state import HarnessError, OwnershipError, Registry, ScopeConflict  # noqa: E402
from test_harness_m1 import make_repo, spec  # noqa: E402


def _mp_bind_worker(state_dir: str, repo_dir: str, agent_id: str, client: str) -> str:
    """별도 프로세스에서 IdentityStore.bind를 동시 호출해 flock 직렬화를 검증하는 도우미."""
    return IdentityStore(Path(state_dir)).bind(agent_id, client, repo_dir)["agent_id"]


def _mp_start_worker(state_dir: str, repo_dir: str, agent_id: str) -> str:
    """별도 프로세스에서 startup.start를 동시 호출해 세션 중복 차단을 검증하는 도우미."""
    reg = Registry(Path(state_dir), repo=Path(repo_dir))
    r = start(reg, Path(repo_dir), env={"HARNESS_AGENT_ID": agent_id, "HARNESS_CLIENT": "codex"})
    return r["status"]


class M13DefectRegressionTests(unittest.TestCase):
    """M1.3 결함 수정 회귀 테스트 모음 — 모든 쓰기는 setUp에서 만든 임시 디렉터리에만 격리된다."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="harness-m13-test-"))
        self.repo = make_repo(self.tmp)
        self.state = self.tmp / "state"
        self.reg = Registry(self.state, repo=self.repo)
        self.ar = AgentRegistry(self.state)
        for aid in ("agent-a", "agent-b", "agent-c"):
            self.ar.register(aid, f"Fixture {aid}", "test", "codex")
        self.ev = Evidence(self.reg, self.repo)

    # ---------------------------------------------------------------- 1. Lease / Session / Epoch
    def test_01_released_or_expired_lease_blocks_run_heartbeat_and_writes(self):
        """해제 또는 만료된 Lease로는 시험 실행·heartbeat·update·transition·재해제가 불가하며,
        명시적 takeover로만 epoch를 올려 재획득할 수 있어야 한다."""
        s1 = self.ar.start_session("agent-a")["session_id"]
        t = self.reg.create(spec(), "agent-a", session=s1)
        self.reg.release("t-alpha", "agent-a", session=s1)
        self.assertFalse(self.reg.lease_active(self.reg.load("t-alpha")))

        with self.assertRaises(OwnershipError):
            self.ev.run("t-alpha", "agent-a", "ok", session=s1)
        with self.assertRaises(OwnershipError):
            self.reg.heartbeat("t-alpha", "agent-a", session=s1)
        with self.assertRaises(OwnershipError):
            self.reg.update("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], {"notes": "after release"}, session=s1)
        with self.assertRaises(OwnershipError):
            self.reg.transition("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], "implementing", session=s1)
        with self.assertRaises(OwnershipError):
            self.reg.release("t-alpha", "agent-a", session=s1)

        # 명시적 takeover로 재획득하면 epoch가 1 -> 2로 증가하고 다시 실행 가능해야 한다.
        reacq = self.reg.takeover("t-alpha", "agent-a", "explicit reacquire after release", session=s1)
        self.assertEqual(reacq["lease_epoch"], 2)
        self.assertTrue(self.reg.lease_active(reacq))
        self.assertEqual(self.ev.run("t-alpha", "agent-a", "ok", session=s1)["status"], "PASS")

    def test_02_session_swap_enforced_across_all_write_apis_and_locked_takeover(self):
        """세션 교체 후 옛 세션·세션 누락은 update/transition/heartbeat/release/evidence 모두에서 거부되고,
        takeover는 잠금 안에서 실제 이전 세션 활성 여부를 재검사해야 한다."""
        old = self.ar.start_session("agent-a")["session_id"]
        self.reg.create(spec(), "agent-a", session=old)
        # 이전 세션이 아직 활성인데 prev_session_ended=True를 거짓으로 넘겨도 잠금 안에서 거부되어야 한다.
        with self.assertRaises(OwnershipError):
            self.reg.takeover("t-alpha", "agent-a", "spoofed resume", session="unregistered-s", prev_session_ended=True)

        new = self.ar.start_session("agent-a")["session_id"]
        current = self.reg.takeover("t-alpha", "agent-a", "continuation after new session", session=new)
        self.assertEqual(current["owner_session"], new)

        # 세션 누락(None)과 옛 세션(old) 모두 모든 쓰기 경로에서 거부된다.
        for bad_sess in (None, old):
            with self.assertRaises(OwnershipError):
                self.reg.update("t-alpha", "agent-a", current["revision"], {"notes": "bad"}, session=bad_sess)
            with self.assertRaises(OwnershipError):
                self.reg.transition("t-alpha", "agent-a", current["revision"], "implementing", session=bad_sess)
            with self.assertRaises(OwnershipError):
                self.reg.heartbeat("t-alpha", "agent-a", session=bad_sess)
            with self.assertRaises(OwnershipError):
                self.reg.release("t-alpha", "agent-a", session=bad_sess)
            with self.assertRaises(OwnershipError):
                self.ev.run("t-alpha", "agent-a", "ok", session=bad_sess)

        # 정상 새 세션(new)은 성공한다.
        ok = self.reg.update("t-alpha", "agent-a", current["revision"], {"notes": "valid"}, session=new)
        self.assertEqual(ok["notes"], "valid")

    # ---------------------------------------------------------------- 2. Takeover scope overlap
    def test_03_takeover_blocks_scope_overlap_unless_explicitly_shared(self):
        """동일 에이전트가 만든 중첩 작업 중 하나를 다른 에이전트가 인수하면 범위 충돌(ScopeConflict)로 차단하고,
        allow_shared_scope=True일 때만 shared_scope_with에 명시 기록한다."""
        self.reg.create(spec("t-alpha", scope=("pkg",)), "agent-a")
        self.reg.create(spec("t-beta", scope=("pkg/src",)), "agent-a")
        self.reg.release("t-beta", "agent-a")
        with self.assertRaises(ScopeConflict):
            self.reg.takeover("t-beta", "agent-b", "handoff with hidden overlap")
        shared = self.reg.takeover("t-beta", "agent-b", "explicit shared scope", allow_shared_scope=True)
        self.assertIn("t-alpha", shared["shared_scope_with"])

    # ---------------------------------------------------------------- 3. DONE preconditions
    def test_04_done_blocked_by_postflight_and_allowed_only_with_user_approval(self):
        """Postflight가 BLOCKED이면 done 전이를 거부하고, 명시적 사용자 승인(done_with_postflight_blocked)이
        기록된 경우에만 예외적으로 완료를 허용한다."""
        self.reg.create(spec(), "agent-a")
        take_snapshot(self.reg, self.repo, "t-alpha", "agent-a")
        self.ev.run("t-alpha", "agent-a", "ok")
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "agent-a")["overall"], "VERIFIED")
        (self.repo / "outside.txt").write_text("out of scope change\n")
        self.assertEqual(postflight(self.reg, self.repo, "t-alpha", "agent-a")["status"], "BLOCKED")

        for st in ("implementing", "verifying"):
            self.reg.transition("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], st)
        with self.assertRaises(HarnessError) as ctx:
            self.reg.transition("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], "done")
        self.assertIn("BLOCKED", str(ctx.exception))

        # 사용자 승인 기록 시에는 완료 가능(승인은 감사 이력에 남는다).
        self.reg.record_approval("t-alpha", "agent-a", "done_with_postflight_blocked", "사용자: 범위 밖 파일 확인 완료")
        done_t = self.reg.transition("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], "done")
        self.assertEqual(done_t["state"], "done")

    def test_05_done_refuses_stale_verification_after_source_change(self):
        """verify로 VERIFIED를 캐시한 뒤 범위 소스가 변경되어 실시간 판정이 STALE이면 done 전이를 거부해야 한다."""
        self.reg.create(spec(), "agent-a")
        self.ev.run("t-alpha", "agent-a", "ok")
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "agent-a")["overall"], "VERIFIED")
        (self.repo / "pkg" / "new.py").write_text("# modified after verify\n")

        for st in ("implementing", "verifying"):
            self.reg.transition("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], st)
        with self.assertRaises(HarnessError) as ctx:
            self.reg.transition("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], "done")
        self.assertIn("STALE", str(ctx.exception))

        # 재실행 후에는 done 성공.
        self.ev.run("t-alpha", "agent-a", "ok")
        done_t = self.reg.transition("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], "done")
        self.assertEqual(done_t["state"], "done")

    # ---------------------------------------------------------------- 4. Concurrency (start / bind)
    def test_06_parallel_start_serializes_and_prevents_double_ok(self):
        """동일 Agent ID로 여러 프로세스/스레드가 동시에 start를 호출해도 정확히 하나만 OK, 나머지는 DUPLICATE_SESSION이어야 한다."""
        IdentityStore(self.state).bind("agent-a", "codex", str(self.repo))
        with mp.Pool(4) as pool:
            statuses = pool.starmap(_mp_start_worker, [(str(self.state), str(self.repo), "agent-a")] * 4)
        self.assertEqual(statuses.count("OK"), 1, statuses)
        self.assertEqual(statuses.count("DUPLICATE_SESSION"), 3, statuses)

    def test_07_concurrent_bind_preserves_all_bindings_across_processes(self):
        """서로 다른 에이전트가 동시에 IdentityStore.bind를 호출해도 바인딩 손실이 없어야 한다."""
        pairs = [("agent-a", "codex"), ("agent-b", "claude-code"), ("agent-c", "antigravity")]
        with mp.Pool(3) as pool:
            returned = pool.starmap(_mp_bind_worker, [(str(self.state), str(self.repo), a, c) for a, c in pairs])
        self.assertEqual(sorted(returned), ["agent-a", "agent-b", "agent-c"])
        durable = sorted(r["agent_id"] for r in IdentityStore(self.state).load())
        self.assertEqual(durable, ["agent-a", "agent-b", "agent-c"])

    # ---------------------------------------------------------------- 5. Evidence contract / mid-run / order
    def test_08_command_contract_change_invalidates_previous_pass(self):
        """같은 command id의 argv·env·cwd 계약이 변경되면 이전 PASS 증거가 STALE로 판정되어야 한다."""
        t = self.reg.create(spec(), "agent-a")
        self.ev.run("t-alpha", "agent-a", "ok")
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "agent-a")["overall"], "VERIFIED")

        new_cmd = dict(t["test_commands"][0])
        new_cmd["argv"] = new_cmd["argv"][:-1] + ["--fail-probe"]
        self.reg.update("t-alpha", "agent-a", self.reg.load("t-alpha")["revision"], {"test_commands": [new_cmd]})
        v = verify(self.reg, self.repo, "t-alpha", "agent-a", persist=False)
        self.assertEqual(v["criteria"][0]["verdict"], "STALE")
        self.assertIn("contract", v["criteria"][0]["reason"])

    def test_09_mid_run_scope_change_marked_stale_and_completion_order_preserved(self):
        """시험 실행 도중 범위 파일이 변경되면 scope_changed_during_run=True로 STALE 판정되고,
        동일 초 내 연속 실행은 completed_ns 기준 실제 완료 순서로 정렬되어야 한다."""
        cmds = [
            {"id": "slow", "argv": [sys.executable, str(HERE / "test_harness_m1.py"), "--sleep-probe", "0.4"],
             "level": "unit", "criteria": ["c1"]},
            {"id": "ok", "argv": [sys.executable, str(HERE / "test_harness_m1.py"), "--ok-probe"],
             "level": "unit", "criteria": ["c1"]},
        ]
        self.reg.create(spec(cmds=cmds), "agent-a")

        def mutate_mid_run():
            time.sleep(0.15)
            (self.repo / "pkg" / "mod.py").write_text("X = 999\n")

        th = threading.Thread(target=mutate_mid_run)
        th.start()
        rec_slow = self.ev.run("t-alpha", "agent-a", "slow")
        th.join()
        self.assertTrue(rec_slow["scope_changed_during_run"])
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "agent-a", persist=False)["criteria"][0]["verdict"], "STALE")

        # 이어서 같은 초 안에 깨끗한 ok 실행 시 최신 완료(completed_ns)가 ok로 선택되어 VERIFIED가 된다.
        rec_ok = self.ev.run("t-alpha", "agent-a", "ok")
        self.assertGreater(rec_ok["completed_ns"], rec_slow["completed_ns"])
        self.assertEqual(self.ev.records("t-alpha")[-1]["evidence_id"], rec_ok["evidence_id"])
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "agent-a", persist=False)["criteria"][0]["verdict"], "VERIFIED")

    # ---------------------------------------------------------------- 6. Worktree consistency
    def test_10_other_worktree_blocked_and_not_persisted(self):
        """등록된 작업트리가 아닌 다른 linked worktree에서는 postflight/verify/snapshot/evidence run이
        거짓 PASS를 반환하거나 기존 판정을 덮어쓰지 않아야 한다."""
        sibling = self.tmp / "sibling-wt"
        subprocess.run(["git", "-C", str(self.repo), "worktree", "add", "--detach", str(sibling)],
                       check=True, capture_output=True)
        details = spec()
        details["worktree"] = str(self.repo)
        self.reg.create(details, "agent-a")
        take_snapshot(self.reg, self.repo, "t-alpha", "agent-a")
        (self.repo / "outside.txt").write_text("dirty in real worktree\n")

        real_pf = postflight(self.reg, self.repo, "t-alpha", "agent-a", persist=True)
        self.assertEqual(real_pf["status"], "BLOCKED")

        # 잘못된 작업트리에서의 postflight는 WORKTREE_MISMATCH BLOCKED이며 기존 저장본을 덮어쓰지 않는다.
        wrong_pf = postflight(self.reg, sibling, "t-alpha", "agent-a", persist=True)
        self.assertEqual(wrong_pf["status"], "BLOCKED")
        self.assertEqual(wrong_pf["findings"][0]["code"], "WORKTREE_MISMATCH")
        self.assertFalse(wrong_pf.get("persisted", True))
        self.assertEqual(self.reg.load("t-alpha")["last_postflight"]["repo"], str(self.repo.resolve()))

        # verify와 evidence run, snapshot도 잘못된 작업트리를 거부한다.
        wrong_v = verify(self.reg, sibling, "t-alpha", "agent-a", persist=True)
        self.assertEqual(wrong_v["overall"], "WORKTREE_MISMATCH")
        with self.assertRaises(HarnessError):
            Evidence(self.reg, sibling).run("t-alpha", "agent-a", "ok")
        with self.assertRaises(HarnessError):
            take_snapshot(self.reg, sibling, "t-alpha", "agent-a")

    # ---------------------------------------------------------------- 7. First event & Atomic handoff / release
    def test_11_first_event_interruption_reconciled_and_handoff_required_for_ready(self):
        """create 직후 이벤트 기록이 중단돼 events.jsonl이 비어도 다음 쓰기에서 recovered_missing_event를 남기고,
        handoff.md가 없거나 변조되면 release가 거짓으로 'ready'를 기록하지 않아야 한다."""
        with patch.object(self.reg, "_append_event", side_effect=OSError("simulated crash after task.json")):
            with self.assertRaises(OSError):
                self.reg.create(spec(), "agent-a")
        t = self.reg.load("t-alpha")
        self.reg.update("t-alpha", "agent-a", t["revision"], {"notes": "resumed"})
        ev_types = [e["type"] for e in self.reg.events("t-alpha")]
        self.assertEqual(ev_types, ["recovered_missing_event", "update"])

        # handoff.md 없이 release -> missing_handoff (거짓 ready 금지).
        rel1 = self.reg.release("t-alpha", "agent-a")
        self.assertEqual(rel1["handoff_status"], "missing_handoff")

        # 재인수 후 정상 handoff 생성 -> release 시 ready.
        self.reg.takeover("t-alpha", "agent-a", "generate real handoff")
        take_snapshot(self.reg, self.repo, "t-alpha", "agent-a")
        h = generate(self.reg, self.repo, "t-alpha", "agent-a")
        self.assertTrue(Path(h["path"]).is_file())
        self.assertEqual(self.reg.load("t-alpha")["handoff_meta"]["sha256"], h["sha256"])
        rel2 = self.reg.release("t-alpha", "agent-a")
        self.assertEqual(rel2["handoff_status"], "ready")

        # handoff.md가 변조되면 stale_handoff로 감지된다.
        self.reg.takeover("t-alpha", "agent-a", "tamper check")
        Path(h["path"]).write_text("tampered\n")
        rel3 = self.reg.release("t-alpha", "agent-a")
        self.assertEqual(rel3["handoff_status"], "stale_handoff")

    # ---------------------------------------------------------------- 8. Independent reviewer role separation
    def test_12_reviewer_role_separation_allows_review_task_and_blocks_implementers(self):
        """전용 독립 검토 작업을 제3자 검토자가 인수하면 role='reviewer'로 분리되어 independent_review 제출 및
        검증 완료가 가능해야 하며, 원 생성자·구현자·비활성 세션·타인 세션은 여전히 거부되어야 한다."""
        s_a = self.ar.start_session("agent-a")["session_id"]
        s_b = self.ar.start_session("agent-b")["session_id"]
        s_c = self.ar.start_session("agent-c")["session_id"]

        self.reg.create(spec(criteria=[{"id": "c1", "accept_attestations": ["independent_review"]}]),
                        "agent-a", session=s_a)
        self.reg.release("t-alpha", "agent-a", session=s_a)

        # 원 생성자(agent-a)는 reviewer 역할을 맡을 수 없다.
        with self.assertRaises(OwnershipError):
            self.reg.takeover("t-alpha", "agent-a", "self review attempt", session=s_a, role="reviewer")

        # 제3자(agent-b)가 인수하면 전용 검토 작업이므로 자동으로 role='reviewer' 부여.
        t_rev = self.reg.takeover("t-alpha", "agent-b", "independent review", session=s_b)
        self.assertEqual(t_rev["owner_role"], "reviewer")

        review_doc = self.repo / "pkg" / "review.md"
        review_doc.write_text("# Independent Review\nChecked.\n")

        # 타인 세션(s_c)이나 종료된 세션으로는 independent_review 제출 불가.
        with self.assertRaises(HarnessError):
            self.ev.attach("t-alpha", "agent-b", [str(review_doc)], ["c1"], "static", "PASS",
                           "independent_review", session=s_c, review_scope="pkg", review_basis="basis")
        self.ar.end_session(s_c, "done")
        with self.assertRaises(HarnessError):
            self.ev.attach("t-alpha", "agent-c", [str(review_doc)], ["c1"], "static", "PASS",
                           "independent_review", session=s_c, review_scope="pkg", review_basis="basis")

        # 검토자(agent-b)의 활성 세션(s_b)으로 independent_review 제출 성공 -> VERIFIED!
        take_snapshot(self.reg, self.repo, "t-alpha", "agent-b")
        rec = self.ev.attach("t-alpha", "agent-b", [str(review_doc)], ["c1"], "static", "PASS",
                             "independent_review", session=s_b, review_scope="pkg", review_basis="reran all tests")
        self.assertTrue(rec["independence"]["ok"])
        v = verify(self.reg, self.repo, "t-alpha", "agent-b")
        self.assertEqual(v["overall"], "VERIFIED")

        # 검토 작업 완료(done) 전이도 정상 통과.
        for st in ("implementing", "verifying", "done"):
            self.reg.transition("t-alpha", "agent-b", self.reg.load("t-alpha")["revision"], st, session=s_b)
        self.assertEqual(self.reg.load("t-alpha")["state"], "done")


def _verify_codex_probes() -> int:
    """Codex가 작성한 원본 isolated-probes.py를 그대로 실행해 0/33 결함 재현을 확인한다."""
    rc_common = subprocess.run(
        ["git", "-C", str(HERE.parent.parent), "rev-parse", "--path-format=absolute", "--git-common-dir"],
        check=True, capture_output=True, text=True,
    ).stdout.strip()
    probe = Path(rc_common) / "agent_harness" / "tasks" / "harness-independent-review-20261125" / "review-artifacts" / "isolated-probes.py"
    if not probe.is_file():
        print(f"ERROR: Codex probe script not found at {probe}", file=sys.stderr)
        return 2
    env = dict(os.environ)
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    env["PYTHONPATH"] = str(HERE)
    p = subprocess.run([sys.executable, str(probe)], env=env, capture_output=True, text=True)
    print(p.stdout, end="")
    if p.stderr:
        print(p.stderr, end="", file=sys.stderr)
    # isolated-probes.py는 33/33 재현 시 exit 0, 결함이 사라져 0/33이면 exit 1을 반환한다.
    if "Observed 0/33 target behaviours" in p.stdout:
        print("CODEX_PROBES_VERIFIED_ZERO_REPRODUCED")
        return 0
    print("ERROR: Some Codex defect probes still reproduced!", file=sys.stderr)
    return 1


if __name__ == "__main__":
    if "--verify-codex-probes" in sys.argv:
        sys.exit(_verify_codex_probes())
    unittest.main()
