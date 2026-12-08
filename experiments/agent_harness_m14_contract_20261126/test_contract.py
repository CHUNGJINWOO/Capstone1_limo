"""운영 계약 회귀. 원래 독립 검토 자료와 다른 상태를 읽거나 쓰지 않는다."""
import json
import multiprocessing as mp
import subprocess
import sys
from pathlib import Path

from test_cutover import CutoverTests
from test_sqlite import HERE, LEGACY, Candidate, Store, killed_writer
from hlib.state import HarnessError
from migration import import_json


def write_worker(root, worktree, sid, gate, results):
    app = Candidate(Store(root), worktree)
    gate.wait()
    wins, conflicts = 0, 0
    while wins < 20 and conflicts < 120:
        rev = app.task("t-alpha")["revision"]
        try:
            app.edit("t-alpha", "agent-a", sid, 2, rev, {"notes": f"worker write {wins}"})
        except HarnessError as err:
            if str(err) != "task revision changed":
                raise
            conflicts += 1
        else:
            wins += 1
    results.put((wins, conflicts))


class ContractTests(CutoverTests):
    # 기존 회귀는 test_cutover에서 별도 발견한다.
    def test_checkout_binding_requires_explicit_matching_evidence(self):
        for index, (old_path, owner) in enumerate(((None, "agent-a"), ("old-project", None),
                                                   ("/historical/project", "agent-b"))):
            with self.subTest(old_path=old_path, owner=owner):
                raw = json.loads((self.tdir / "task.json").read_text())
                raw.update(worktree=old_path, owner=owner, lease_expires_at="2099-01-01T00:00:00+00:00")
                (self.tdir / "task.json").write_text(json.dumps(raw))
                store = Store.init(self.root / f"db-{index}")
                import_json(store, self.legacy)
                store.register("agent-a", {})
                sid = store.start("agent-a")["session_id"]
                app = Candidate(store, self.repo)
                self.assertFalse(store.active(app.task("t-alpha")))
                with self.assertRaisesRegex(HarnessError, "WORKTREE_MISMATCH"):
                    app.takeover("t-alpha", "agent-a", sid, "fixture")
                with self.assertRaisesRegex(HarnessError, "explicit approval"):
                    app.adopt_worktree("t-alpha", "agent-a", sid, 1, old_path, owner, "")
                with self.assertRaisesRegex(HarnessError, "changed"):
                    app.adopt_worktree("t-alpha", "agent-a", sid, 77, old_path, owner, "fixture approval")
                adopted = app.adopt_worktree("t-alpha", "agent-a", sid, 1, old_path, owner, "fixture approval")
                self.assertEqual(adopted["owner"], owner)
                self.assertFalse(store.active(adopted))
                if owner != "agent-a":
                    with self.assertRaisesRegex(HarnessError, "owner approval"):
                        app.takeover("t-alpha", "agent-a", sid, "fixture")
                task = app.takeover("t-alpha", "agent-a", sid, "fixture", approval="owner approval", revision=2)
                self.assertEqual(task["lease_epoch"], 2)
                self.assertEqual(app.edit("t-alpha", "agent-a", sid, 2, task["revision"],
                                          {"notes": "fixture"})["notes"], "fixture")
                with self.assertRaisesRegex(HarnessError, "inactive imported"):
                    app.adopt_worktree("t-alpha", "agent-a", sid, task["revision"], str(self.repo), "agent-a", "ok")

    def test_default_root_is_fenced_in_two_linked_worktrees(self):
        base = self.repo / ".git/agent_harness"
        self.legacy.rename(base)
        peer = self.root / "linked"
        subprocess.run(["git", "-C", self.repo, "worktree", "add", "--detach", peer],
                       capture_output=True, check=True)
        self.cut("init", "--default-legacy")
        self.cut("freeze", "--writers-drained")
        store = Store.init(self.control / "sqlite")
        import_json(store, self.control / "legacy-frozen")
        self.cut("activate")
        for worktree in (self.repo, peer):
            old = subprocess.run([sys.executable, "-B", LEGACY / "harness.py", "--repo", worktree,
                                  "task", "list"], capture_output=True, text=True)
            self.assertNotEqual(old.returncode, 0)
            routed = self.cli(HERE / "cutover.py", ["--root", self.control, "--repo", worktree,
                                                    "route", "task", "show", "t-alpha"])
            self.assertEqual(json.loads(routed.stdout)["revision"], 1)
        self.assertTrue(base.is_file())

    def test_resource_and_agent_legacy_option_spellings(self):
        store = self.activated()
        store.register("agent-a", {})
        sid = store.start("agent-a")["session_id"]
        import os
        env = dict(os.environ, HARNESS_AGENT_ID="agent-a", HARNESS_SESSION_ID=sid)
        self.sql(store.root, "agent", "status", "agent-a", "--status", "RUNNING", env=env)
        reg = self.sql(store.root, "resource", "register", "pkg/mod.py", "--name", "resource fixture",
                       "--category", "01", "--type", "SOURCE", "--tasks", "t-alpha",
                       "--agents", "agent-a", "--status", "ACTIVE", "--verification", "UNKNOWN",
                       "--backup", "UNKNOWN", "--storage", "local", env=env)
        row = json.loads(reg.stdout)
        self.assertEqual(row["task_ids"], ["t-alpha"])
        self.assertEqual(row["agent_ids"], ["agent-a"])
        found = json.loads(self.sql(store.root, "resource", "search", "--agent", "agent-a").stdout)
        self.assertEqual([r["resource_id"] for r in found], [row["resource_id"]])

    def test_terminal_import_is_readable_but_never_reassigned(self):
        f = self.tdir / "task.json"
        f.write_text(json.dumps(dict(json.loads(f.read_text()), state="done", worktree=None)))
        store = self.activated()
        store.register("agent-a", {})
        sid = store.start("agent-a")["session_id"]
        app = Candidate(store, self.repo)
        self.assertEqual(app.resume("t-alpha")["state"], "done")
        with self.assertRaisesRegex(HarnessError, "nonterminal"):
            app.adopt_worktree("t-alpha", "agent-a", sid, 1, None, "agent-a", "fixture")
        self.assertEqual(app.task("t-alpha")["revision"], 1)

    def test_default_root_pre_activation_abort(self):
        base = self.repo / ".git/agent_harness"
        self.legacy.rename(base)
        body = (base / "tasks/t-alpha/task.json").read_bytes()
        self.cut("init", "--default-legacy")
        self.cut("freeze", "--writers-drained")
        self.cut("abort")
        self.assertEqual((base / "tasks/t-alpha/task.json").read_bytes(), body)

    def test_historical_fail_visible_and_done_without_current_evidence_refused(self):
        ev = self.tdir / "evidence/recorded-fail.json"
        ev.write_text(json.dumps(dict(task_id="t-alpha", evidence_id="recorded-fail",
                                      status="FAIL", criteria=["c1"], artifacts=[])))
        store = self.activated()
        store.register("agent-a", {})
        sid = store.start("agent-a")["session_id"]
        app = Candidate(store, self.repo)
        app.takeover("t-alpha", "agent-a", sid, "fixture")
        app.snapshot("t-alpha", "agent-a", sid, 2)
        for state in ("implementing", "verifying"):
            app.transition("t-alpha", "agent-a", sid, 2, app.task("t-alpha")["revision"], state)
        result = self.sql(store.root, "verify", "t-alpha", "--agent", "agent-a", code=2)
        self.assertEqual(json.loads(result.stdout)["overall"], "NOT_VERIFIED")
        histories = self.sql(store.root, "evidence", "list", "t-alpha")
        self.assertEqual(json.loads(histories.stdout)[0]["status"], "FAIL")
        with self.assertRaisesRegex(HarnessError, "NOT_VERIFIED/PASS"):
            app.transition("t-alpha", "agent-a", sid, 2, app.task("t-alpha")["revision"], "done")

    def test_legacy_epoch_missing_and_delayed_epoch_rejected(self):
        store = self.activated()
        store.register("agent-a", {})
        sid = store.start("agent-a")["session_id"]
        app = Candidate(store, self.repo)
        app.takeover("t-alpha", "agent-a", sid, "first")
        self.sql(store.root, "task", "heartbeat", "t-alpha", "--agent", "agent-a", "--session", sid, code=2)
        app.lease("t-alpha", "agent-a", sid, 2, release=True)
        app.takeover("t-alpha", "agent-a", sid, "second")
        r = self.sql(store.root, "task", "heartbeat", "t-alpha", "--agent", "agent-a",
                     "--session", sid, "--epoch", "2", code=2)
        self.assertIn("stale lease", r.stderr)
        self.sql(store.root, "task", "heartbeat", "t-alpha", "--agent", "agent-a",
                 "--session", sid, "--epoch", "3")

    def test_concurrent_commits_and_targeted_kill_leave_contiguous_events(self):
        store = self.activated()
        store.register("agent-a", {})
        sid = store.start("agent-a")["session_id"]
        task = Candidate(store, self.repo).takeover("t-alpha", "agent-a", sid, "fixture")
        ctx = mp.get_context("fork")
        gate, results = ctx.Event(), ctx.Queue()
        writers = [ctx.Process(target=write_worker, args=(store.root, self.repo, sid, gate, results))
                   for _ in range(4)]
        for writer in writers:
            writer.start()
        try:
            gate.set()
            for _ in range(6):
                ready = ctx.Event()
                child = ctx.Process(target=killed_writer, args=(store.root, self.repo, sid, ready, "task"))
                child.start()
                try:
                    self.assertTrue(ready.wait(8))
                finally:
                    if child.is_alive():
                        child.kill()
                    child.join(8)
                self.assertEqual(child.exitcode, -9)
            counts = [results.get(timeout=10) for _ in writers]
            self.assertEqual([n for n, _ in counts], [20] * 4)
            with store.tx() as c:
                revisions = [json.loads(raw)["detail"]["revision"] for raw, in c.execute(
                    "SELECT payload FROM events WHERE task='t-alpha' ORDER BY seq")
                    if json.loads(raw)["type"] == "update"]
                self.assertEqual(revisions, list(range(task["revision"] + 1, task["revision"] + 81)))
                self.assertEqual(store.task(c, "t-alpha")["revision"], task["revision"] + 80)
            self.assertTrue(store.check()["ok"])
            print(f"concurrent commits={sum(n for n, _ in counts)}, killed writers=6, contiguous events=80", flush=True)
        finally:
            for writer in writers:
                writer.join(2)
                if writer.is_alive():
                    writer.kill()
                    writer.join()


# unittest가 상속한 14개와 가져온 원본 클래스를 이 모듈에서 다시 세지 않게 한다.
for _name in tuple(CutoverTests.__dict__):
    if _name.startswith("test_"):
        setattr(ContractTests, _name, None)
del CutoverTests
