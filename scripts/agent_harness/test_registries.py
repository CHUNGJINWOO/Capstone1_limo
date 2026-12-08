"""Agent Registry · Resource Registry 시험 (임시 Git 저장소, 네트워크·ROS 없음).

Agent: 4개 에이전트 등록, 같은 에이전트 모델 변경(ID 유지·이력 보존), 세션 교체, 작업 인계, lease 만료 인계,
       이전 세션 증거 차단, 동시 작업 충돌 감지, 독립 검증 기록(자기 검토 거부·같은 모델 경고), UNKNOWN 처리, 비밀값 거부.
Resource: 등록·검색, 다중 라벨 검색, 중복 경로/내용 감지, 잘못된 경로·심볼릭 링크, 이동 시 ID 유지, 변경·누락 감지,
          논리 Archive, Task/Agent 연동, Context Builder 연동(의존 자료 필수 포함), 동시 등록.
실행: python3 -m unittest -v test_registries
"""
import datetime as dt
import json
import multiprocessing as mp
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from hlib import context as ctxmod  # noqa: E402
from hlib.agents import AgentError, AgentRegistry  # noqa: E402
from hlib.evidence import Evidence, verify  # noqa: E402
from hlib.resources import ResourceError, ResourceRegistry  # noqa: E402
from hlib.state import HarnessError, OwnershipError, Registry, ScopeConflict  # noqa: E402

AGENTS = [("claude-01", "Claude Code #1", "Anthropic", "Claude Code"), ("claude-02", "Claude Code #2", "Anthropic", "Claude Code"),
          ("codex-01", "Codex", "OpenAI", "Codex"), ("antigravity-01", "Antigravity", "Google", "Antigravity")]


def make_repo(tmp: Path) -> Path:
    repo = tmp / "repo"
    (repo / "pkg").mkdir(parents=True)
    (repo / "data" / "bag1").mkdir(parents=True)
    (repo / "pkg" / "mod.py").write_text("X = 1\n")
    (repo / "pkg" / "cfg.yaml").write_text("a: 1\n")
    (repo / "data" / "bag1" / "b.db3").write_bytes(b"\0" * 100)
    (repo / "AGENTS.md").write_text("# A\n## 5. Verification Rules\nDo not invent.\n")
    subprocess.run(["git", "-C", str(repo), "init", "-q", "-b", "main"], check=True)
    subprocess.run(["git", "-C", str(repo), "-c", "user.email=t@t", "-c", "user.name=t", "add", "."], check=True)
    subprocess.run(["git", "-C", str(repo), "-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", "i"], check=True)
    return repo


def spec(tid="t-1", scope=("pkg",)):
    return {"task_id": tid, "title": "T", "goal": "G", "scope_paths": list(scope),
            "criteria": [{"id": "c1", "accept_levels": ["unit"]},
                         {"id": "rev", "accept_levels": ["unit", "static"], "accept_attestations": ["independent_review"]}],
            "test_commands": [{"id": "ok", "argv": [sys.executable, str(HERE / "test_registries.py"), "--ok-probe"],
                               "level": "unit", "criteria": ["c1"]}]}


def _register(state, i):
    ResourceRegistry(Path(state), Path(state).parent / "repo").register(
        f"pkg/f{i}.txt", f"f{i}", "02", "SOURCE", ["PYTHON"])


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.repo = make_repo(self.tmp)
        self.state = self.tmp / "state"
        self.reg = Registry(self.state, repo=self.repo)
        self.ar = AgentRegistry(self.state)
        for aid, name, prov, cli in AGENTS:
            self.ar.register(aid, name, prov, cli)
        self.ev = Evidence(self.reg, self.repo)


class AgentTests(Base):
    def test_four_agents_unknown_defaults(self):
        lst = {a["agent_id"]: a for a in self.ar.list()}
        self.assertEqual(set(lst), {a[0] for a in AGENTS})
        a = lst["codex-01"]
        self.assertEqual((a["model"], a["model_source"], a["detected_status"], a["usage"]["remaining"]),
                         ("UNKNOWN", "unknown", "UNKNOWN", "UNKNOWN"))
        with self.assertRaises(AgentError):
            self.ar.register("claude-01", "dup", "x", "y")
        with self.assertRaises(AgentError):
            self.ar.register("Bad ID", "x", "y", "z")

    def test_model_change_keeps_id_and_history(self):
        self.ar.update_profile("claude-01", {"model": "claude-opus-5-5", "effort": "high"})
        self.ar.update_profile("claude-01", {"model": "claude-sonnet-5-5"})
        a = self.ar.load("claude-01")
        self.assertEqual((a["agent_id"], a["model"], a["model_source"]), ("claude-01", "claude-sonnet-5-5", "manual"))
        hist = [e for e in self.ar.events("claude-01") if e["type"] == "profile"]
        self.assertEqual([h["after"].get("model") for h in hist], ["claude-opus-5-5", "claude-sonnet-5-5"])

    def test_sessions_supersede_and_heartbeat(self):
        s1 = self.ar.start_session("claude-02", model="m1")
        s2 = self.ar.start_session("claude-02", model="m2")
        self.assertFalse(self.ar.session_active(s1["session_id"]))
        self.assertEqual(self.ar.session(s1["session_id"])["end_reason"], "superseded_by_new_session")
        with self.assertRaises(AgentError):
            self.ar.heartbeat(s1["session_id"])
        self.ar.heartbeat(s2["session_id"], task_id="t-1")
        a = self.ar.with_detected(self.ar.load("claude-02"))
        self.assertEqual((a["detected_status"], a["current_task"]), ("RUNNING", "t-1"))

    def test_rate_limited_handoff_blocks_old_session_evidence(self):
        s1 = self.ar.start_session("claude-01", model="opus")["session_id"]
        self.reg.create(spec(), "claude-01", session=s1)
        self.ar.set_status("claude-01", "RATE_LIMITED", "usage limit reached", usage_remaining="0 (seen in UI)")
        s2 = self.ar.start_session("codex-01", model="gpt")["session_id"]
        with self.assertRaises(OwnershipError):  # lease still active, no user note
            self.reg.takeover("t-1", "codex-01", "claude-01 rate limited", session=s2)
        t = self.reg.takeover("t-1", "codex-01", "claude-01 rate limited", user_approval_note="user: codex continues", session=s2)
        hist = t["owner_history"]
        self.assertEqual([h["agent"] for h in hist], ["claude-01", "codex-01"])
        self.assertEqual(hist[1]["from_session"], s1)
        with self.assertRaises(OwnershipError):  # 이전 담당·세션의 증거 제출 차단
            self.ev.run("t-1", "claude-01", "ok", session=s1)
        r = self.ev.run("t-1", "codex-01", "ok", session=s2)
        self.assertEqual((r["status"], r["provenance"]["model"]), ("PASS", "gpt"))
        self.assertEqual(self.ar.load("claude-01")["usage"]["source"], "manual")

    def test_same_agent_new_session_is_handoff(self):
        s1 = self.ar.start_session("claude-01")["session_id"]
        self.reg.create(spec(), "claude-01", session=s1)
        p = self.reg.task_dir("t-1") / "task.json"
        d = json.loads(p.read_text())
        d["lease_expires_at"] = (dt.datetime.now().astimezone() - dt.timedelta(minutes=1)).isoformat()
        p.write_text(json.dumps(d))
        s2 = self.ar.start_session("claude-01")["session_id"]
        self.reg.takeover("t-1", "claude-01", "process restarted", session=s2)
        with self.assertRaises(OwnershipError):
            self.ev.run("t-1", "claude-01", "ok", session=s1)  # 같은 Agent ID라도 옛 세션은 차단
        self.assertEqual(self.ev.run("t-1", "claude-01", "ok", session=s2)["status"], "PASS")

    def test_concurrent_task_conflict_detected(self):
        self.reg.create(spec("t-a", ("pkg",)), "claude-01")
        with self.assertRaises(ScopeConflict):
            self.reg.create(spec("t-b", ("pkg",)), "claude-02")

    def test_independent_review_rules(self):
        s_impl = self.ar.start_session("claude-01", model="opus")["session_id"]
        self.reg.create(spec(), "claude-01", session=s_impl)
        self.ev.run("t-1", "claude-01", "ok", session=s_impl)
        with self.assertRaises(HarnessError):  # 자기 검토
            self.ev.attach("t-1", "claude-01", [], ["rev"], "static", "PASS", "independent_review", session=s_impl,
                           review_scope="all", review_basis="self")
        s_rev = self.ar.start_session("claude-02", model="opus")["session_id"]
        with self.assertRaises(HarnessError):  # 범위·근거 없음
            self.ev.attach("t-1", "claude-02", [], ["rev"], "static", "PASS", "independent_review", session=s_rev)
        r = self.ev.attach("t-1", "claude-02", ["pkg/mod.py"], ["rev"], "static", "PASS", "independent_review",
                           session=s_rev, review_scope="pkg/mod.py", review_basis="read diff, reran unit test")
        self.assertIn("same_model", r["independence"]["warnings"])  # 다른 ID여도 같은 모델이면 경고
        v = {c["criterion"]: c["verdict"] for c in verify(self.reg, self.repo, "t-1", "claude-01")["criteria"]}
        self.assertEqual(v, {"c1": "VERIFIED", "rev": "VERIFIED"})

    def test_no_secrets_and_status_values(self):
        with self.assertRaises(AgentError):
            self.ar.update_profile("codex-01", {"notes": "api_key = 'sk-abcdefghijklmnopqrstuv'"})
        with self.assertRaises(AgentError):
            self.ar.set_status("codex-01", "SLEEPING")
        self.ar.set_status("antigravity-01", "OFFLINE", "user closed app")
        self.assertEqual(self.ar.load("antigravity-01")["manual_status"], "OFFLINE")


class ResourceTests(Base):
    def setUp(self):
        super().setUp()
        self.rr = ResourceRegistry(self.state, self.repo)

    def test_register_search_multi_label(self):
        a = self.rr.register("pkg/mod.py", "module", "02", "SOURCE", ["PYTHON", "SAFETY"], task_ids=["t-1"], agent_ids=["claude-01"])
        self.rr.register("data/bag1", "bag", "06", "ROSBAG", ["ros", "NETWORK"], verification="ROSBAG")  # 별칭 ros→ROS2
        self.assertTrue(a["resource_id"].startswith("RES-02-"))
        self.assertEqual([r["name"] for r in self.rr.search(labels_all=["PYTHON", "SAFETY"])], ["module"])
        self.assertEqual({r["name"] for r in self.rr.search(labels_any=["NETWORK", "SAFETY"])}, {"module", "bag"})
        self.assertIn("ROS2", self.rr.search(text="bag")[0]["labels"])
        self.assertEqual(self.rr.search(task_id="t-1")[0]["name"], "module")
        with self.assertRaises(ResourceError):
            self.rr.register("pkg/cfg.yaml", "x", "02", "CONFIG", ["PYTON"])  # 오타 라벨 거부(근접 후보 안내)

    def test_duplicates_bad_paths_symlinks(self):
        self.rr.register("pkg/mod.py", "module", "02", "SOURCE", ["PYTHON"])
        with self.assertRaises(ResourceError):
            self.rr.register("./pkg//mod.py", "again", "02", "SOURCE", ["PYTHON"])  # 정규화 후 같은 경로
        (self.repo / "pkg" / "copy.py").write_text("X = 1\n")
        r = self.rr.register("pkg/copy.py", "copy", "02", "SOURCE", ["PYTHON"])
        self.assertTrue(r["possible_duplicate_of"])  # 같은 내용 감지(거부는 아님)
        for bad in ("../outside", "/etc/passwd", "nope/missing.txt"):
            with self.assertRaises(ResourceError):
                self.rr.register(bad, "b", "02", "SOURCE", ["PYTHON"])
        os.symlink(self.repo / "pkg", self.repo / "lnk")
        with self.assertRaises(ResourceError):
            self.rr.register("lnk/mod.py", "via link", "02", "SOURCE", ["PYTHON"])

    def test_move_keeps_id_and_detects_change_missing(self):
        r = self.rr.register("pkg/cfg.yaml", "cfg", "02", "CONFIG", ["YAML"])
        os.rename(self.repo / "pkg" / "cfg.yaml", self.repo / "pkg" / "cfg2.yaml")
        self.assertEqual(self.rr.check()[0]["state"], "MISSING")
        m = self.rr.move(r["resource_id"], "pkg/cfg2.yaml")
        self.assertEqual((m["resource_id"], [h["path"] for h in m["path_history"]]), (r["resource_id"], ["pkg/cfg.yaml", "pkg/cfg2.yaml"]))
        self.assertEqual(self.rr.check()[0]["state"], "OK")
        (self.repo / "pkg" / "cfg2.yaml").write_text("a: 2\n")
        self.assertEqual(self.rr.check()[0]["state"], "CHANGED")
        b = self.rr.register("data/bag1", "bag", "06", "ROSBAG", [])
        (self.repo / "data" / "bag1" / "new.db3").write_bytes(b"1")
        self.assertEqual({c["resource_id"]: c["state"] for c in self.rr.check()}[b["resource_id"]], "CHANGED")

    def test_logical_archive(self):
        r = self.rr.register("pkg/mod.py", "module", "02", "SOURCE", ["PYTHON"])
        self.rr.archive(r["resource_id"], "superseded by formal package")
        self.assertEqual(self.rr.search(text="module"), [])
        self.assertEqual(self.rr.search(text="module", include_archived=True)[0]["lifecycle"], "ARCHIVED")
        self.assertTrue((self.repo / "pkg" / "mod.py").exists())  # 물리 파일은 그대로

    def test_concurrent_registration(self):
        for i in range(8):
            (self.repo / "pkg" / f"f{i}.txt").write_text(str(i))
        ps = [mp.Process(target=_register, args=(str(self.state), i)) for i in range(8)]
        [p.start() for p in ps]
        [p.join(30) for p in ps]
        ids = [r["resource_id"] for r in self.rr.all()]
        self.assertEqual(len(ids), 8)
        self.assertEqual(len(set(ids)), 8)

    def test_context_includes_dependency_resources_without_labels(self):
        self.rr.register("data/bag1", "unlabelled bag", "06", "ROSBAG", [])
        self.rr.register("pkg/cfg.yaml", "labelled cfg", "02", "CONFIG", ["YAML", "SAFETY_CRITICAL"])
        s = spec("t-ctx", ("pkg",))
        s["dependency_paths"] = ["data/bag1"]
        self.reg.create(s, "claude-01")
        r = ctxmod.build(self.reg, self.repo, "t-ctx", "L1", ref="HEAD", persist=False)
        self.assertIn("Required resources", r["text"])
        self.assertIn("unlabelled bag", r["text"])  # 라벨 없어도 의존 자료라 필수 포함
        self.assertIn("labelled cfg", r["text"])
        small = ctxmod.build(self.reg, self.repo, "t-ctx", "L1", ref="HEAD", persist=False,
                             budget_bytes=r["metrics"]["mandatory_bytes"] + 10)
        self.assertIn("unlabelled bag", small["text"])


class IdentityTests(Base):
    """Agent ID 자동 식별: 환경 변수 > 바인딩 규칙 > 미식별(추측 금지), 두 Claude 인스턴스 구분, 중복 세션 감지."""

    def _env(self, sess="chat-A", **kw):
        e = {"CLAUDECODE": "1", "CLAUDE_CODE_SESSION_ID": sess, "CLAUDE_EFFORT": "low",
             "CLAUDE_CODE_MESSAGING_TOKEN": "tok-SHOULD-NOT-BE-READ"}
        e.update(kw)
        return e

    def test_unidentified_without_setup(self):
        from hlib.startup import start
        r = start(self.reg, self.repo, env=self._env())
        self.assertEqual(r["status"], "UNIDENTIFIED")
        self.assertIn("identity bind", r["message"])

    def test_bind_per_worktree_distinguishes_two_claudes(self):
        from hlib.identity import IdentityStore, resolve
        wt2 = self.tmp / "wt2"
        wt2.mkdir()
        st = IdentityStore(self.state)
        st.bind("claude-01", "claude-code", str(self.repo))
        st.bind("claude-02", "claude-code", str(wt2))
        self.assertEqual(resolve(self.state, self.repo, self._env())["agent_id"], "claude-01")
        self.assertEqual(resolve(self.state, wt2, self._env())["agent_id"], "claude-02")
        st.bind("claude-02", "claude-code", str(self.repo), instance="b")  # 같은 worktree에 두 번째 인스턴스
        st.bind("claude-01", "claude-code", str(self.repo), instance="a")
        self.assertEqual(resolve(self.state, self.repo, self._env())["status"], "AMBIGUOUS")  # 추측하지 않음
        self.assertEqual(resolve(self.state, self.repo, self._env(HARNESS_INSTANCE="b"))["agent_id"], "claude-02")
        self.assertEqual(resolve(self.state, self.repo, self._env(HARNESS_AGENT_ID="codex-01"))["source"], "env:HARNESS_AGENT_ID")

    def test_start_session_reuse_duplicate_and_resume(self):
        from hlib.identity import IdentityStore
        from hlib.startup import start
        IdentityStore(self.state).bind("claude-01", "claude-code", str(self.repo))
        r1 = start(self.reg, self.repo, env=self._env("chat-A"))
        self.assertEqual((r1["status"], r1["action"]), ("OK", "started"))
        s = self.ar.session(r1["session_id"])
        self.assertNotIn("chat-A", json.dumps(s))  # 외부 세션 ID 원문 저장 안 함(해시만)
        self.assertNotIn("tok-SHOULD", json.dumps(s))
        self.assertEqual(s["effort"], "low")       # CLAUDE_EFFORT 자동 반영
        r2 = start(self.reg, self.repo, env=self._env("chat-A"))
        self.assertEqual((r2["action"], r2["session_id"]), ("reused", r1["session_id"]))
        self.reg.create(spec(), "claude-01", session=r1["session_id"])
        r3 = start(self.reg, self.repo, env=self._env("chat-B"))  # 다른 창이 같은 ID로 시작
        self.assertEqual(r3["status"], "DUPLICATE_SESSION")
        r4 = start(self.reg, self.repo, force_new_session=True, env=self._env("chat-B"))
        self.assertEqual(r4["status"], "OK")
        self.assertTrue(r4["my_tasks"][0]["needs_takeover_for_this_session"])
        with self.assertRaises(OwnershipError):  # 이전 세션은 증거 제출 불가
            self.ev.run("t-1", "claude-01", "ok", session=r1["session_id"])
        self.reg.takeover("t-1", "claude-01", "new chat", session=r4["session_id"], prev_session_ended=True)
        self.assertEqual(self.ev.run("t-1", "claude-01", "ok", session=r4["session_id"])["status"], "PASS")

    def test_model_change_keeps_id_via_start(self):
        from hlib.identity import IdentityStore
        from hlib.startup import start
        IdentityStore(self.state).bind("codex-01", "codex", str(self.repo))
        r = start(self.reg, self.repo, env={"HARNESS_CLIENT": "codex", "HARNESS_MODEL": "model-x"})
        self.assertEqual((r["agent_id"], self.ar.session(r["session_id"])["model"]), ("codex-01", "model-x"))
        r2 = start(self.reg, self.repo, force_new_session=True, env={"HARNESS_CLIENT": "codex", "HARNESS_MODEL": "model-y"})
        self.assertEqual((r2["agent_id"], self.ar.session(r2["session_id"])["model"]), ("codex-01", "model-y"))


if __name__ == "__main__":
    if "--ok-probe" in sys.argv:
        sys.exit(0)
    unittest.main()
