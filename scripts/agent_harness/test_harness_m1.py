"""M1 tests on throw-away git repos (no network, no ROS, no real robot).

Covers: registry concurrency (revision conflict, parallel writers lose nothing), scope conflicts,
lease-based resume/takeover, evidence/verifier verdicts (missing, failing, stale, tampered, claim-only,
insufficient level, blocked), policy denial and approval gating, postflight preservation/out-of-scope/
secret detection, context freshness + metrics, handoff generation, M0 pass-through.
Run: python3 -m unittest -v test_harness_m1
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
from hlib.evidence import Evidence, verify  # noqa: E402
from hlib.handoff import generate  # noqa: E402
from hlib.policy import check_command  # noqa: E402
from hlib.postflight import postflight, take_snapshot  # noqa: E402
from hlib.state import (HarnessError, OwnershipError, Registry, RevisionConflict,  # noqa: E402
                        ScopeConflict)
import harness  # noqa: E402


def sh(repo, *a):
    subprocess.run(["git", "-C", str(repo), *a], check=True, capture_output=True)


def make_repo(tmp: Path) -> Path:
    repo = tmp / "repo"
    (repo / "pkg").mkdir(parents=True)
    (repo / "other").mkdir()
    (repo / "pkg" / "mod.py").write_text("X = 1\n")
    (repo / "other" / "theirs.py").write_text("Y = 1\n")
    (repo / "AGENTS.md").write_text("# A\n## 5. Verification Rules\nDo not invent.\n## 16. Repository Safety\nNo.\n## 9. Docs\nx\n")
    (repo / "CODE_INDEX.md").write_text("# idx\n- pkg/mod.py depth codec\n- other/theirs.py fleet\n")
    sh(repo, "init", "-q", "-b", "main")
    sh(repo, "-c", "user.email=t@t", "-c", "user.name=t", "add", ".")
    sh(repo, "-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", "init")
    return repo


def spec(tid="t-alpha", scope=("pkg",), cmds=None, criteria=None):
    return {"task_id": tid, "title": "T", "goal": "G", "scope_paths": list(scope), "output_paths": ["pkg/out"],
            "keywords": ["depth"],
            "criteria": criteria or [{"id": "c1", "description": "unit ok", "accept_levels": ["unit"]}],
            "test_commands": cmds or [{"id": "ok", "argv": [sys.executable, str(HERE / "test_harness_m1.py"), "--ok-probe"],
                                        "level": "unit", "criteria": ["c1"]}]}


def _writer(state_dir, tid, agent, n):
    reg = Registry(Path(state_dir))
    done = 0
    while done < n:
        t = reg.load(tid)
        try:
            reg.update(tid, agent, t["revision"], {"notes": f"{agent}-{done}"})
            done += 1
        except RevisionConflict:
            continue


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.repo = make_repo(self.tmp)
        self.reg = Registry(self.tmp / "state")
        self.ev = Evidence(self.reg, self.repo)


class RegistryTests(Base):
    def test_create_requires_scope_and_unique(self):
        with self.assertRaises(HarnessError):
            self.reg.create({"task_id": "abc", "title": "t", "goal": "g"}, "A")
        self.reg.create(spec(), "A")
        with self.assertRaises(HarnessError):
            self.reg.create(spec(), "A")

    def test_revision_conflict_no_lost_update(self):
        t = self.reg.create(spec(), "A")
        self.reg.update("t-alpha", "A", t["revision"], {"notes": "first"})
        with self.assertRaises(RevisionConflict):
            self.reg.update("t-alpha", "A", t["revision"], {"notes": "stale write"})
        self.assertEqual(self.reg.load("t-alpha")["notes"], "first")

    def test_parallel_writers_all_recorded(self):
        self.reg.create(spec(), "A")
        # same owner from 4 processes (e.g. parallel sub-agents): every update must land exactly once
        ps = [mp.Process(target=_writer, args=(str(self.tmp / "state"), "t-alpha", "A", 10)) for _ in range(4)]
        [p.start() for p in ps]
        [p.join(60) for p in ps]
        ev = [e for e in self.reg.events("t-alpha") if e["type"] == "update"]
        self.assertEqual(len(ev), 40)
        self.assertEqual(self.reg.load("t-alpha")["revision"], 41)
        self.assertEqual(sorted(e["revision"] for e in ev), list(range(2, 42)))

    def test_scope_conflict_between_agents(self):
        self.reg.create(spec(), "A")
        with self.assertRaises(ScopeConflict):
            self.reg.create(spec("t-beta", scope=("pkg/sub",)), "B")
        t = self.reg.create(spec("t-gamma", scope=("other",)), "B")
        self.assertEqual(t["shared_scope_with"], [])
        t2 = self.reg.create(spec("t-delta", scope=("pkg",)), "B", allow_shared_scope=True)
        self.assertEqual(t2["shared_scope_with"], ["t-alpha"])

    def test_non_owner_cannot_update_and_takeover_rules(self):
        t = self.reg.create(spec(), "A")
        with self.assertRaises(OwnershipError):
            self.reg.update("t-alpha", "B", t["revision"], {"notes": "x"})
        with self.assertRaises(OwnershipError):  # lease active
            self.reg.takeover("t-alpha", "B", "A hit usage limit")
        t = self.reg.takeover("t-alpha", "B", "A hit usage limit", user_approval_note="user: B continues")
        self.assertEqual(t["owner"], "B")

    def test_resume_after_lease_expiry(self):
        self.reg.create(spec(), "A")
        # simulate an interrupted agent: lease in the past
        p = self.reg.task_dir("t-alpha") / "task.json"
        d = json.loads(p.read_text())
        d["lease_expires_at"] = (dt.datetime.now().astimezone() - dt.timedelta(minutes=1)).isoformat()
        p.write_text(json.dumps(d))
        t = self.reg.takeover("t-alpha", "B", "A interrupted")
        self.assertEqual((t["owner"], t["handoff_status"]), ("B", "taken_over"))
        kinds = [e["type"] for e in self.reg.events("t-alpha")]
        self.assertIn("takeover", kinds)

    def test_done_requires_verified(self):
        t = self.reg.create(spec(), "A")
        t = self.reg.transition("t-alpha", "A", t["revision"], "implementing")
        t = self.reg.transition("t-alpha", "A", t["revision"], "verifying")
        with self.assertRaises(HarnessError):
            self.reg.transition("t-alpha", "A", t["revision"], "done")
        with self.assertRaises(HarnessError):
            self.reg.transition("t-alpha", "A", t["revision"], "blocked")  # needs reason


class EvidenceTests(Base):
    def test_missing_then_pass_then_stale(self):
        self.reg.create(spec(), "A")
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["criteria"][0]["verdict"], "UNVERIFIED")
        r = self.ev.run("t-alpha", "A", "ok")
        self.assertEqual((r["status"], r["exit_code"]), ("PASS", 0))
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["overall"], "VERIFIED")
        (self.repo / "pkg" / "out").mkdir()
        (self.repo / "pkg" / "out" / "res.json").write_text("{}")  # outputs do not stale evidence
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["overall"], "VERIFIED")
        (self.repo / "pkg" / "mod.py").write_text("X = 2\n")  # code change after the test
        v = verify(self.reg, self.repo, "t-alpha", "A")
        self.assertEqual(v["criteria"][0]["verdict"], "STALE")

    def test_failing_command_is_failed_and_kept(self):
        self.reg.create(spec(cmds=[{"id": "bad", "argv": [sys.executable, str(HERE / "test_harness_m1.py"), "--fail-probe"],
                                    "level": "unit", "criteria": ["c1"]}]), "A")
        r = self.ev.run("t-alpha", "A", "bad")
        self.assertEqual(r["status"], "FAIL")
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["criteria"][0]["verdict"], "FAILED")
        self.assertTrue(self.ev.resolve(r["artifacts"][0]).exists())
        self.assertNotEqual(r["artifacts"][0]["ref"], "abs")  # no machine-specific absolute path stored

    def test_claim_does_not_verify_and_level_mismatch(self):
        self.reg.create(spec(), "A")
        self.ev.attach("t-alpha", "A", [], ["c1"], "unit", "PASS")  # agent_claim
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["criteria"][0]["verdict"], "UNVERIFIED")
        with self.assertRaises(HarnessError):  # 구현자 자신의 "독립 검토"는 거부
            self.ev.attach("t-alpha", "A", ["pkg/mod.py"], ["c1"], "gazebo", "PASS", attestation="independent_review",
                           session="A-s1", review_scope="all", review_basis="read code")
        v = verify(self.reg, self.repo, "t-alpha", "A")["criteria"][0]
        self.assertEqual(v["verdict"], "UNVERIFIED")

    def test_tampered_log_invalid(self):
        self.reg.create(spec(), "A")
        r = self.ev.run("t-alpha", "A", "ok")
        self.ev.resolve(r["artifacts"][0]).write_text("edited\n")
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["criteria"][0]["verdict"], "INVALID")

    def test_blocked_criterion_visible(self):
        self.reg.create(spec(criteria=[{"id": "c1", "accept_levels": ["unit"]},
                                       {"id": "hw", "accept_levels": ["real_limo"], "blocked_by": "no LIMO available"}]), "A")
        self.ev.run("t-alpha", "A", "ok")
        v = verify(self.reg, self.repo, "t-alpha", "A")
        self.assertEqual(v["overall"], "NOT_VERIFIED")
        self.assertEqual(v["criteria"][1]["verdict"], "BLOCKED")

    def test_undeclared_command_rejected(self):
        self.reg.create(spec(), "A")
        with self.assertRaises(HarnessError):
            self.ev.run("t-alpha", "A", "rm-everything")


class PolicyTests(Base):
    def test_denials(self):
        for argv in (["sudo", "ls"], ["git", "push"], ["git", "-C", ".", "commit", "-m", "x"], ["rm", "-rf", "/"],
                     ["ssh", "ROBOT_USER@limo"], ["bash", "-c", "x"], ["python3", "-c", "import os"]):
            self.assertEqual(check_command(argv, [])["decision"], "DENY", argv)
        self.assertEqual(check_command(["git", "status"], [])["decision"], "ALLOW")
        # a script handed a remote target needs approval, whatever the account is called
        self.assertEqual(check_command(["python3", "deploy.py", "someone@robot"], [])["decision"], "NEEDS_APPROVAL")

    def test_motor_needs_recorded_approval(self):
        argv = ["ros2", "launch", "x", "y.launch.py", "allow_motor_drive:=true"]
        self.assertEqual(check_command(argv, [])["decision"], "NEEDS_APPROVAL")
        self.reg.create(spec(cmds=[{"id": "drive", "argv": argv, "level": "real_limo", "criteria": ["c1"]}]), "A")
        r = self.ev.run("t-alpha", "A", "drive")
        self.assertEqual(r["status"], "BLOCKED")  # not executed
        self.reg.record_approval("t-alpha", "A", "real_limo_connect_or_motor", "사용자: 바퀴 부양 상태에서 승인")
        self.assertEqual(check_command(argv, self.reg.load("t-alpha")["approvals"])["decision"], "ALLOW")
        with self.assertRaises(HarnessError):
            self.reg.record_approval("t-alpha", "A", "git_write_or_pr", "  ")


class PostflightTests(Base):
    def test_preserved_and_violations(self):
        (self.repo / "other" / "theirs.py").write_text("Y = 2  # other agent's uncommitted work\n")
        self.reg.create(spec(), "A")
        take_snapshot(self.reg, self.repo, "t-alpha", "A")
        (self.repo / "pkg" / "new.py").write_text("Z = 1\n")
        r = postflight(self.reg, self.repo, "t-alpha", "A")
        self.assertEqual(r["status"], "PASS", r["findings"])
        self.assertEqual(r["preserved_preexisting"], 1)
        (self.repo / "other" / "theirs.py").write_text("Y = 3\n")          # damage other work
        (self.repo / "outside.txt").write_text("x\n")                       # out of scope
        (self.repo / "pkg" / "cfg.py").write_text("password = hunter22\n")  # secret
        r = postflight(self.reg, self.repo, "t-alpha", "A")
        codes = {f["code"] for f in r["findings"]}
        self.assertEqual(r["status"], "BLOCKED")
        self.assertTrue({"PREEXISTING_CHANGED", "OUT_OF_SCOPE_CHANGE", "SECRET_PATTERN"} <= codes, codes)

    def test_registry_inside_repo_is_ignored(self):
        reg = Registry(self.repo / "harness_state")  # state dir placed inside the repository
        reg.create(spec(), "A")
        take_snapshot(reg, self.repo, "t-alpha", "A")
        Evidence(reg, self.repo).run("t-alpha", "A", "ok")  # writes logs/evidence/events under harness_state/
        r = postflight(reg, self.repo, "t-alpha", "A")
        self.assertEqual(r["status"], "PASS", r["findings"])

    def test_secret_patterns_precision(self):
        from hlib.common import find_secrets
        code_like = ["token: u64,", "hb.token = core_->issue_token(now_ns());", "def send(self, token=None):",
                     "c.send(0.1, token=pre)", "password = getpass.getpass()", "api_key = os.environ['X']"]
        for line in code_like:
            self.assertEqual(find_secrets(line), [], line)
        secret_like = ["password = hunter22", 'token: "abcd1234efgh"', "token=abcd1234secret",
                       "Authorization: Bearer abcdefghijklmnopqrstu", "key tskey-auth-k123", 'API_KEY="s3cr3tvalue"']
        for line in secret_like:
            self.assertTrue(find_secrets(line), line)

    def test_outputs_not_scanned(self):
        self.reg.create(spec(), "A")
        take_snapshot(self.reg, self.repo, "t-alpha", "A")
        (self.repo / "pkg" / "out").mkdir()
        (self.repo / "pkg" / "out" / "gen.py").write_text("password = hunter22\n")
        (self.repo / "pkg" / "out" / "__pycache__").mkdir()
        (self.repo / "pkg" / "out" / "__pycache__" / "x.pyc").write_bytes(b"x")
        r = postflight(self.reg, self.repo, "t-alpha", "A")
        self.assertEqual(r["status"], "PASS", r["findings"])
        self.assertEqual(r["changed_in_outputs"], 2)

    def test_no_snapshot_blocks(self):
        self.reg.create(spec(), "A")
        self.assertEqual(postflight(self.reg, self.repo, "t-alpha", "A")["status"], "BLOCKED")


class ContextHandoffTests(Base):
    def test_context_levels_metrics_and_freshness(self):
        self.reg.create(spec(), "A")
        (self.repo / "AGENTS.md").write_text((self.repo / "AGENTS.md").read_text() + "\nlocal edit\n")
        l0 = ctxmod.build(self.reg, self.repo, "t-alpha", "L0", ref="HEAD")
        l2 = ctxmod.build(self.reg, self.repo, "t-alpha", "L2", ref="HEAD")
        self.assertLess(l0["metrics"]["bytes"], l2["metrics"]["bytes"])
        fr = {f["doc"]: f["vs_ref"] for f in l2["freshness"]}
        self.assertEqual(fr["AGENTS.md"], "DIFFERS_FROM_REF")
        self.assertIn("AGENTS.md@HEAD", l2["text"])          # excerpt taken from the ref, not the local edit
        self.assertIn("pkg/mod.py", l2["text"])               # CODE_INDEX keyword hit
        self.assertFalse(l2["metrics"]["token_count_measured"])
        with self.assertRaises(ctxmod.ContextBudgetError):  # mandatory rules never silently truncated
            ctxmod.build(self.reg, self.repo, "t-alpha", "L2", ref="HEAD", budget_bytes=500)
        mand = l2["metrics"]["mandatory_bytes"]
        small = ctxmod.build(self.reg, self.repo, "t-alpha", "L2", ref="HEAD", budget_bytes=mand + 50)
        self.assertTrue(small["metrics"]["omitted"])
        self.assertIn("## OMITTED", small["text"])
        self.assertIn("Mandatory safety conditions", small["text"])

    def test_l3_full_sources(self):
        s = spec()
        s["related_sources"] = ["pkg/mod.py"]
        self.reg.create(s, "A")
        r = ctxmod.build(self.reg, self.repo, "t-alpha", "L3", ref="HEAD")
        self.assertIn("### FULL pkg/mod.py", r["text"])
        self.assertEqual(r["metrics"]["omitted"], [])

    def test_context_redacts_secrets(self):
        s = spec()
        s["goal"] = "use token=abcd1234secret for x"
        self.reg.create(s, "A")
        r = ctxmod.build(self.reg, self.repo, "t-alpha", "L0", ref="HEAD")
        self.assertNotIn("abcd1234secret", r["text"])

    def test_handoff(self):
        self.reg.create(spec(), "A")
        take_snapshot(self.reg, self.repo, "t-alpha", "A")
        self.ev.run("t-alpha", "A", "ok")
        h = generate(self.reg, self.repo, "t-alpha", "A")
        text = Path(h["path"]).read_text()
        self.assertEqual(h["verification"], "VERIFIED")
        for s in ("## Verification", "## Postflight", "## Next steps", "## Resume", "HANDOFF.md"):
            self.assertIn(s, text)

    def test_cli_roundtrip_and_m0_passthrough(self):
        sp = self.tmp / "spec.json"
        sp.write_text(json.dumps(spec()))
        base = ["--repo", str(self.repo), "--state-dir", str(self.tmp / "state")]
        self.assertEqual(harness.main(base + ["task", "create", "--spec", str(sp), "--agent", "A"]), 0)
        self.assertEqual(harness.main(base + ["verify", "t-alpha", "--agent", "A"]), 2)
        self.assertEqual(harness.main(base + ["evidence", "run", "t-alpha", "--agent", "A", "--cmd", "ok"]), 0)
        self.assertEqual(harness.main(base + ["verify", "t-alpha", "--agent", "A"]), 0)
        self.assertEqual(harness.main(base + ["task", "update", "t-alpha", "--agent", "B", "--rev", "1", "--set-json", "{}"]), 2)
        self.assertEqual(harness.main(base + ["resume", "t-alpha"]), 0)
        rc = harness.main(["preflight", "--repo", str(self.repo), "--agent", "A", "--task-id", "x", "--skip-ros",
                           "--no-siblings", "--json-out", str(self.tmp / "pf.json")])
        self.assertIn(rc, (0, 2))
        self.assertTrue((self.tmp / "pf.json").exists())


def _crash_writer(state_dir, tid):
    reg = Registry(Path(state_dir))
    while True:
        t = reg.load(tid)
        try:
            reg.update(tid, "A", t["revision"], {"notes": "x" * 2000})
        except RevisionConflict:
            pass


def _slow_probe_argv(seconds):
    return [sys.executable, str(HERE / "test_harness_m1.py"), "--sleep-probe", str(seconds)]


class RobustnessTests(Base):
    def test_kill9_during_writes_keeps_state_consistent(self):
        self.reg.create(spec(), "A")
        for _ in range(3):
            p = mp.Process(target=_crash_writer, args=(str(self.tmp / "state"), "t-alpha"))
            p.start()
            import time as _t
            _t.sleep(0.4)
            os.kill(p.pid, 9)
            p.join()
        t = self.reg.load("t-alpha")  # must parse (atomic replace)
        t = self.reg.heartbeat("t-alpha", "A")  # next write reconciles a possibly lost last event
        ev = self.reg.events("t-alpha")
        revs = [e["revision"] for e in ev if "revision" in e]
        self.assertEqual(max(revs), t["revision"])
        self.assertLessEqual(self.reg.last_corrupt_event_lines, 1)
        leftovers = [f for f in (self.reg.task_dir("t-alpha")).iterdir() if f.name.endswith(".tmp")]
        self.assertLessEqual(len(leftovers), 3)  # orphan tmp files may remain; never a torn task.json

    def test_takeover_during_long_run_invalidates_evidence(self):
        self.reg.create(spec(cmds=[{"id": "slow", "argv": _slow_probe_argv(1.5), "level": "unit", "criteria": ["c1"]}]), "A")
        p = self.reg.task_dir("t-alpha") / "task.json"
        def expire_and_takeover():
            import time as _t
            _t.sleep(0.5)
            d = json.loads(p.read_text())
            d["lease_expires_at"] = (dt.datetime.now().astimezone() - dt.timedelta(minutes=1)).isoformat()
            from hlib.common import atomic_write_json
            atomic_write_json(p, d)
            Registry(self.tmp / "state").takeover("t-alpha", "B", "A stalled")
        import threading
        th = threading.Thread(target=expire_and_takeover)
        th.start()
        r = self.ev.run("t-alpha", "A", "slow")
        th.join()
        self.assertFalse(r["ownership_ok"])
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "B")["criteria"][0]["verdict"], "INVALID")

    def test_non_owner_cannot_produce_evidence_but_reviewer_can(self):
        self.reg.create(spec(), "A")
        with self.assertRaises(OwnershipError):
            self.ev.run("t-alpha", "B", "ok")
        with self.assertRaises(OwnershipError):
            self.ev.attach("t-alpha", "B", [], ["c1"], "unit", "PASS")
        self.ev.attach("t-alpha", "Reviewer", ["pkg/mod.py"], ["c1"], "unit", "PASS", attestation="independent_review",
                       session="rev-s1", review_scope="pkg/mod.py", review_basis="read diff and reran tests")

    def test_scope_normalisation_and_rejections(self):
        s = spec(scope=("./pkg/", "pkg//sub/.."))
        t = self.reg.create(s, "A")
        self.assertEqual(t["scope_paths"], ["pkg"])
        for bad in (("/etc",), ("../x",), (".",), ("pkg/*.py",)):
            with self.assertRaises(HarnessError, msg=bad):
                self.reg.create(spec("t-bad", scope=bad), "Z")
        os.symlink(self.repo / "other", self.repo / "link_to_other")
        reg = Registry(self.tmp / "state2", repo=self.repo)
        with self.assertRaises(HarnessError):
            reg.create(spec("t-link", scope=("link_to_other",)), "Z")

    def test_unsafe_state_dir_not_excluded(self):
        # state dir == a tracked source folder: exclusion would hide real changes -> must not be excluded
        reg = Registry(self.repo / "pkg")
        reg.create(spec(scope=("other",)), "A")
        take_snapshot(reg, self.repo, "t-alpha", "A")
        (self.repo / "pkg" / "mod.py").write_text("X = 99\n")
        r = postflight(reg, self.repo, "t-alpha", "A")
        self.assertIn("pkg/mod.py", r["out_of_scope"])
        with self.assertRaises(HarnessError):
            Registry(self.repo / "st", repo=self.repo).create(spec("t-x", scope=("st",)), "A")

    def test_expectation_commands_dependency_and_age(self):
        crit = [{"id": "c1", "accept_levels": ["unit"], "expect_log_regex": ["ALL_OK"]},
                {"id": "c2", "accept_levels": ["unit"], "commands": ["ok", "ok2"]},
                {"id": "c3", "accept_levels": ["unit"], "max_age_hours": 0.0001}]
        cmds = [{"id": "ok", "argv": [sys.executable, str(HERE / "test_harness_m1.py"), "--ok-probe"], "level": "unit", "criteria": ["c1", "c2", "c3"]},
                {"id": "ok2", "argv": [sys.executable, str(HERE / "test_harness_m1.py"), "--ok-probe"], "level": "unit", "criteria": ["c2"]}]
        s = spec(cmds=cmds, criteria=crit)
        s["dependency_paths"] = ["other"]
        self.reg.create(s, "A")
        self.ev.run("t-alpha", "A", "ok")
        v = {c["criterion"]: c for c in verify(self.reg, self.repo, "t-alpha", "A")["criteria"]}
        self.assertEqual(v["c1"]["verdict"], "EXPECTATION_NOT_MET")  # exit 0 is not enough
        self.assertEqual(v["c2"]["verdict"], "UNVERIFIED")           # ok2 never ran
        import time as _t
        _t.sleep(0.5)
        self.assertEqual(v["c3"]["verdict"] if False else verify(self.reg, self.repo, "t-alpha", "A")["criteria"][2]["verdict"], "EXPIRED")
        self.ev.run("t-alpha", "A", "ok2")
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["criteria"][1]["verdict"], "VERIFIED")
        (self.repo / "other" / "theirs.py").write_text("Y = 5\n")      # dependency changed
        self.assertEqual(verify(self.reg, self.repo, "t-alpha", "A")["criteria"][1]["verdict"], "STALE")

    def test_torn_event_line_is_reported_not_fatal(self):
        self.reg.create(spec(), "A")
        with open(self.reg.task_dir("t-alpha") / "events.jsonl", "a") as f:
            f.write('{"ts": "2026-11-25T00:00:00+09:00", "agent": "A", "ty')
        ev = self.reg.events("t-alpha")
        self.assertEqual(self.reg.last_corrupt_event_lines, 1)
        self.assertTrue(ev)


if __name__ == "__main__":
    if "--fail-probe" in sys.argv:
        sys.exit(1)
    if "--ok-probe" in sys.argv:
        sys.exit(0)
    if "--sleep-probe" in sys.argv:
        import time as _t
        _t.sleep(float(sys.argv[sys.argv.index("--sleep-probe") + 1]))
        sys.exit(0)
    unittest.main()
