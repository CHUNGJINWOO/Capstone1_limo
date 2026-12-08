"""SQLite 후보의 독립 격리 회귀. 모든 작업트리와 저장소는 임시 폴더에 있다."""
import hashlib
import json
import multiprocessing as mp
import os
import sqlite3
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "scripts/agent_harness"))
from hlib.state import HarnessError
from test_harness_m1 import HERE as LEGACY, make_repo, spec
from candidate import Candidate
from migration import archived_file, import_json
from store import Store


def killed_writer(root, repo, session, marker, mode):
    db = Store(root)
    app = Candidate(db, repo)
    if mode == "handoff":
        original = db.write_task

        def pause(*args, **kwargs):
            original(*args, **kwargs)
            marker.set()
            time.sleep(30)

        with patch.object(db, "write_task", pause):
            app.handoff("t-alpha", "agent-a", session, 1)
    else:
        with db.tx(True) as c:
            row = db.task(c, "t-alpha")
            row["title"] = "never committed"
            db.write_task(c, row, "agent-a", "fixture")
            marker.set()
            time.sleep(30)


def compete(root, repo, who, session, gate, results):
    gate.wait()
    try:
        Candidate(Store(root), repo).takeover("t-alpha", who, session, "fixture continuation")
        results.put("acquired")
    except HarnessError as error:
        results.put(str(error))


class SQLiteTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="m14-test-")
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.repo = make_repo(self.root)
        self.db = Store.init(self.root / "sqlite")
        self.app = Candidate(self.db, self.repo)
        for name in ("agent-a", "agent-b", "agent-c"):
            self.db.register(name, {"name": name})
        self.a, self.b, self.c = [self.db.start(name)["session_id"] for name in ("agent-a", "agent-b", "agent-c")]
        self.app.create(spec(), "agent-a", self.a)

    def change(self, changes):
        return self.app.edit("t-alpha", "agent-a", self.a, 1, self.app.task("t-alpha")["revision"], changes)

    def transition(self, dst):
        return self.app.transition("t-alpha", "agent-a", self.a, 1, self.app.task("t-alpha")["revision"], dst)

    def run_evidence(self):
        record = self.app.run("t-alpha", "agent-a", self.a, 1, "ok")
        self.assertEqual(record["status"], "PASS")
        return record

    def prepare_done(self, snap=True):
        if snap:
            self.app.snapshot("t-alpha", "agent-a", self.a, 1)
        self.run_evidence()
        self.transition("implementing")
        self.transition("verifying")

    def test_missing_epoch_rejected(self):
        with self.assertRaisesRegex(HarnessError, "stale lease"):
            self.app.edit("t-alpha", "agent-a", self.a, None, 1, {"title": "changed"})
        self.assertEqual(self.app.task("t-alpha")["revision"], 1)

    def test_missing_session_and_revoked_session(self):
        with self.assertRaisesRegex(HarnessError, "active registered session"):
            self.app.edit("t-alpha", "agent-a", None, 1, 1, {"title": "changed"})
        self.db.end("agent-a", self.a)
        with self.assertRaisesRegex(HarnessError, "active registered session"):
            self.change({"title": "changed"})
        t = self.app.takeover("t-alpha", "agent-b", self.b, "normal continuation")
        self.assertEqual((t["owner"], t["lease_epoch"]), ("agent-b", 2))

    def test_ended_session_cannot_revive_lease(self):
        self.app.lease("t-alpha", "agent-a", self.a, 1, release=True)
        with self.assertRaisesRegex(HarnessError, "stale lease"):
            self.app.lease("t-alpha", "agent-a", self.a, 1)

    def test_expired_lease_and_optimistic_revision(self):
        with self.assertRaisesRegex(HarnessError, "revision"):
            self.app.edit("t-alpha", "agent-a", self.a, 1, 99, {"title": "changed"})
        with patch("store.clock", return_value=10**30):
            with self.assertRaisesRegex(HarnessError, "stale lease"):
                self.change({"title": "changed"})

    def test_parallel_takeover(self):
        self.app.lease("t-alpha", "agent-a", self.a, 1, release=True)
        ctx = mp.get_context("fork")
        gate, results = ctx.Event(), ctx.Queue()
        workers = [ctx.Process(target=compete, args=(self.db.root, self.repo, who, sid, gate, results))
                   for who, sid in (("agent-b", self.b), ("agent-c", self.c))]
        for p in workers:
            p.start()
        gate.set()
        for p in workers:
            p.join(6)
            if p.is_alive():
                p.kill()
                p.join()
            self.assertEqual(p.exitcode, 0)
        self.assertCountEqual([results.get(timeout=1), results.get(timeout=1)],
                              ["acquired", "existing lease is active"])
        self.assertEqual(self.app.task("t-alpha")["lease_epoch"], 2)

    def test_scope_conflict_and_peer_unchanged(self):
        with self.assertRaisesRegex(HarnessError, "scope conflict"):
            self.app.create(spec("t-beta"), "agent-b", self.b)
        self.assertEqual(self.app.task("t-alpha")["owner"], "agent-a")

    def test_missing_snapshot_cannot_finish(self):
        self.prepare_done(snap=False)
        with self.assertRaisesRegex(HarnessError, "VERIFIED/BLOCKED"):
            self.transition("done")
        self.assertEqual(self.app.task("t-alpha")["state"], "verifying")

    def test_fresh_postflight_blocks_previous_pass(self):
        self.prepare_done()
        self.assertEqual(self.app.review_view("t-alpha", "agent-a")[4]["status"], "PASS")
        (self.repo / "other/theirs.py").write_text("outside change\n")
        with self.assertRaisesRegex(HarnessError, "VERIFIED/BLOCKED"):
            self.transition("done")

    def test_baseline_cannot_be_replaced(self):
        self.app.snapshot("t-alpha", "agent-a", self.a, 1)
        rev = self.app.task("t-alpha")["revision"]
        with self.assertRaises(sqlite3.IntegrityError):
            self.app.snapshot("t-alpha", "agent-a", self.a, 1)
        self.assertEqual(self.app.task("t-alpha")["revision"], rev)

    def test_done_seals_artifacts(self):
        self.prepare_done()
        task = self.transition("done")
        with self.db.tx() as c:
            row = json.loads(c.execute("SELECT payload FROM decisions WHERE id=?",
                                       (task["decision_id"],)).fetchone()[0])
        self.assertEqual(row["postflight"]["status"], "PASS")
        self.assertTrue(row["manifest"]["files"])
        for path, mode, sha in row["manifest"]["files"]:
            self.assertEqual(hashlib.sha256(self.db.blob_path(sha).read_bytes()).hexdigest(), sha)

    def test_changed_criterion_and_timeout(self):
        self.run_evidence()
        task = self.app.task("t-alpha")
        self.change({"test_commands": [dict(task["test_commands"][0], timeout_s=42)]})
        self.assertEqual(self.app.review_view("t-alpha", "agent-a")[3]["overall"], "NOT_VERIFIED")
        self.run_evidence()
        self.change({"criteria": [dict(task["criteria"][0], description="new meaning")]})
        self.assertEqual(self.app.review_view("t-alpha", "agent-a")[3]["overall"], "NOT_VERIFIED")

    def test_source_config_dependency_and_wrong_worktree(self):
        for name in ("pkg/test_input.yaml", "other/theirs.py"):
            self.change({"dependency_paths": ["other/theirs.py"]})
            self.run_evidence()
            (self.repo / name).write_text("new text\n")
            self.assertEqual(self.app.review_view("t-alpha", "agent-a")[3]["overall"], "NOT_VERIFIED")
        wrong = self.root / "linked"
        subprocess.run(["git", "-C", str(self.repo), "worktree", "add", "--detach", str(wrong)],
                       check=True, capture_output=True)
        with self.assertRaisesRegex(HarnessError, "WORKTREE_MISMATCH"):
            Candidate(self.db, wrong).review_view("t-alpha", "agent-a")

    def test_owner_changes_during_test(self):
        from hlib.evidence import Evidence
        original = Evidence.run

        def release_then_finish(*args, **kwargs):
            self.app.lease("t-alpha", "agent-a", self.a, 1, release=True)
            self.app.takeover("t-alpha", "agent-b", self.b, "normal continuation")
            return original(*args, **kwargs)

        with patch.object(Evidence, "run", release_then_finish):
            result = self.app.run("t-alpha", "agent-a", self.a, 1, "ok")
        self.assertEqual((result["exit_code"], result["status"], result["ownership_ok"]), (0, "ERROR", False))
        self.assertEqual(self.app.review_view("t-alpha", "agent-b")[3]["criteria"][0]["verdict"], "INVALID")

    def test_heartbeat_during_test_does_not_invalidate(self):
        from hlib.evidence import Evidence
        original = Evidence.run

        def heartbeat(*args, **kwargs):
            self.app.lease("t-alpha", "agent-a", self.a, 1)
            return original(*args, **kwargs)

        with patch.object(Evidence, "run", heartbeat):
            self.run_evidence()

    def test_handoff_release_and_cache_regeneration(self):
        meta = self.app.handoff("t-alpha", "agent-a", self.a, 1)
        t = self.app.lease("t-alpha", "agent-a", self.a, 1, release=True, handoff_id=meta["handoff_id"])
        self.assertEqual(t["handoff_status"], "ready")
        path = Path(self.app.resume("t-alpha")["handoff"])
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), meta["sha256"])
        path.unlink()
        self.assertEqual(hashlib.sha256(Path(self.app.resume("t-alpha")["handoff"]).read_bytes()).hexdigest(),
                         meta["sha256"])

    def test_handoff_stales_when_new_evidence_arrives(self):
        meta = self.app.handoff("t-alpha", "agent-a", self.a, 1)
        self.run_evidence()
        with self.assertRaisesRegex(HarnessError, "handoff missing or stale"):
            self.app.lease("t-alpha", "agent-a", self.a, 1, release=True, handoff_id=meta["handoff_id"])
        self.assertTrue(self.db.active(self.app.task("t-alpha")))

    def test_kill_mid_write_and_mid_handoff(self):
        ctx = mp.get_context("fork")
        for mode in ("task", "handoff"):
            ready = ctx.Event()
            proc = ctx.Process(target=killed_writer, args=(self.db.root, self.repo, self.a, ready, mode))
            proc.start()
            try:
                self.assertTrue(ready.wait(6))
            finally:
                proc.kill()
                proc.join(6)
            self.assertEqual(proc.exitcode, -9)
            with self.db.tx(True) as c:
                self.assertEqual(c.execute("SELECT COUNT(*) FROM handoffs").fetchone(), (0,))
                self.assertEqual(c.execute("SELECT COUNT(*) FROM events").fetchone(), (1,))
            self.assertEqual(self.app.task("t-alpha")["revision"], 1)
        self.assertTrue(self.app.handoff("t-alpha", "agent-a", self.a, 1)["sha256"])

    def test_import_and_backup_restore_preserve_fail_bytes(self):
        source = self.root / "json"
        raw = source / "tasks/t-original"
        (raw / "evidence").mkdir(parents=True)
        (raw / "logs").mkdir()
        t = {**self.app.task("t-alpha"), "task_id": "t-original"}
        (raw / "task.json").write_text(json.dumps(t))
        log = raw / "logs/fail.log"
        log.write_bytes(b"fixture failed\n")
        e = raw / "evidence/original-fail.json"
        e.write_text(json.dumps(dict(task_id="t-original", evidence_id="original-fail", status="FAIL",
                                     artifacts=[dict(ref="state", path="tasks/t-original/logs/fail.log",
                                                     sha256=hashlib.sha256(log.read_bytes()).hexdigest())])))
        files = {path.relative_to(source).as_posix(): path.read_bytes() for path in raw.rglob("*") if path.is_file()}
        dest = Store.init(self.root / "import")
        result = import_json(dest, source)
        self.assertFalse(result["unresolved"])
        backup = dest.backup(self.root / "backup")
        restore = backup.backup(self.root / "restored")
        restore.rotate_generation()
        for name, content in files.items():
            self.assertEqual((source / name).read_bytes(), content)
            self.assertEqual(archived_file(restore, name).read_bytes(), content)
        with restore.tx() as c:
            self.assertEqual(c.execute("PRAGMA integrity_check").fetchone(), ("ok",))
            self.assertFalse(c.execute("PRAGMA foreign_key_check").fetchall())
            self.assertEqual(c.execute("SELECT historical FROM evidence").fetchall(), [(1,)])
            self.assertFalse(restore.active(restore.task(c, "t-original")))

    def test_client_and_schema_rejection(self):
        with Store(self.db.root, client="legacy").tx() as c:
            self.assertEqual(self.db.task(c, "t-alpha")["revision"], 1)
        with self.assertRaisesRegex(HarnessError, "writer version"):
            with Store(self.db.root, client="legacy").tx(True):
                self.fail("old writer entered a transaction")
        with sqlite3.connect(self.db.file) as c:
            c.execute("PRAGMA user_version=99")
        with self.assertRaisesRegex(HarnessError, "state schema"):
            with self.db.tx():
                self.fail("unknown schema was opened")

    def test_review_roles(self):
        self.change({"reviewers": ["agent-b"]})
        artifact = self.root / "review.md"
        artifact.write_text("fixture review")
        args = ([artifact], ["c1"], "static", "PASS", "independent_review", "fixture", "scope", "basis")
        with self.assertRaisesRegex(HarnessError, "designated independent"):
            self.app.attach("t-alpha", "agent-a", self.a, 1, *args)
        rec = self.app.attach("t-alpha", "agent-b", self.b, None, *args)
        self.assertTrue(rec["independence"]["ok"])

    def test_resource_registry_updates_db_then_checks_and_exports(self):
        auth = dict(actor="agent-a", session=self.a)
        resource = self.app.resource("register", "pkg/mod.py", "fixture", "01", "SOURCE", [], **auth)
        self.assertEqual(self.app.resource("search")[0]["resource_id"], resource["resource_id"])
        self.assertEqual(self.app.resource("check")[0]["state"], "OK")
        self.db.end("agent-a", self.a)
        with self.assertRaisesRegex(HarnessError, "active registered session"):
            self.app.resource("archive", resource["resource_id"], "fixture", **auth)

    def test_cli_roundtrip_and_explicit_epoch(self):
        cli = [sys.executable, "-B", str(HERE / "harness_sqlite.py"), "--state-dir", str(self.db.root),
               "--repo", str(self.repo), "--json"]
        auth = ["--agent", "agent-a", "--session", self.a, "--epoch", "1"]
        def call(*args):
            return subprocess.run(cli + list(args), capture_output=True, text=True, check=True, timeout=5)
        self.assertEqual(json.loads(call("task", "show", "t-alpha").stdout)["lease_epoch"], 1)
        self.assertEqual(json.loads(call("snapshot", "t-alpha", *auth).stdout)["task_id"], "t-alpha")
        self.assertEqual(json.loads(call("evidence", "run", "t-alpha", "--cmd", "ok", *auth).stdout)["status"], "PASS")
        self.assertEqual(json.loads(call("verify", "t-alpha").stdout)["overall"], "VERIFIED")
        meta = json.loads(call("handoff", "t-alpha", *auth).stdout)
        self.assertEqual(json.loads(call("task", "release", "t-alpha", "--handoff-id", meta["handoff_id"], *auth).stdout)
                         ["handoff_status"], "ready")
        self.assertTrue(Path(json.loads(call("resume", "t-alpha").stdout)["handoff"]).is_file())

    def test_expired_pending_run_is_reconciled_without_execution(self):
        from hlib.evidence import Evidence
        def interrupted(*args, **kwargs):
            raise KeyboardInterrupt()
        with patch.object(Evidence, "run", interrupted):
            with self.assertRaises(KeyboardInterrupt):
                self.app.run("t-alpha", "agent-a", self.a, 1, "ok")
        self.db.end("agent-a", self.a)
        with self.db.tx(True) as c:
            self.assertEqual(self.db.recover_runs(c), 1)
            self.assertEqual(self.db.recover_runs(c), 0)
            self.assertEqual(json.loads(c.execute("SELECT payload FROM runs").fetchone()[0])["state"], "interrupted")
            self.assertFalse(c.execute("SELECT id FROM evidence").fetchall())

    def test_parallel_start_and_binding_writers(self):
        from concurrent.futures import ThreadPoolExecutor
        self.db.register("agent-d", {"name": "fixture"})
        def start():
            try:
                return self.db.start("agent-d")["agent_id"]
            except HarnessError as exc:
                return str(exc)
        with ThreadPoolExecutor(2) as executor:
            outcomes = list(executor.map(lambda num: start(), range(2)))
        self.assertCountEqual(outcomes, ["agent-d", "DUPLICATE_SESSION"])
        cli = [sys.executable, "-B", str(HERE / "harness_sqlite.py"), "--state-dir", str(self.db.root),
               "--repo", str(self.repo), "identity", "bind"]
        def bind(row):
            return subprocess.run(cli + ["--agent-id", row[0], "--client", row[1]],
                                  capture_output=True, text=True, check=True, timeout=5).returncode
        with ThreadPoolExecutor(2) as executor:
            self.assertEqual(list(executor.map(bind, (("agent-a", "codex"), ("agent-b", "claude-code")))), [0, 0])
        with self.db.tx() as c:
            self.assertEqual(c.execute("SELECT COUNT(*) FROM bindings").fetchone(), (2,))

    def test_handoff_stales_after_input_change(self):
        meta = self.app.handoff("t-alpha", "agent-a", self.a, 1)
        (self.repo / "pkg/mod.py").write_text("changed")
        with self.assertRaisesRegex(HarnessError, "handoff missing or stale"):
            self.app.lease("t-alpha", "agent-a", self.a, 1, release=True, handoff_id=meta["handoff_id"])
        self.assertTrue(self.db.active(self.app.task("t-alpha")))

    def test_full_artifact_destination_leaves_no_evidence(self):
        import errno
        import os
        original = os.link
        def link(source, target):
            if Path(target).parent == self.db.root / "blobs":
                raise OSError(errno.ENOSPC, "fixture storage full")
            return original(source, target)
        with patch("store.os.link", link):
            with self.assertRaisesRegex(OSError, "fixture storage full"):
                self.app.run("t-alpha", "agent-a", self.a, 1, "ok")
        with self.db.tx() as c:
            self.assertEqual(c.execute("SELECT COUNT(*) FROM evidence").fetchone(), (0,))
            self.assertEqual(c.execute("SELECT COUNT(*) FROM blobs").fetchone(), (0,))
        self.assertEqual(list((self.db.root / "blobs").iterdir()), [])

    def test_scope_consent_is_bilateral_and_bound_to_epoch_and_paths(self):
        self.app.create(dict(spec("t-beta", scope=("other",)), output_paths=[]), "agent-b", self.b)
        planned = ("other", "pkg/sub")
        self.app.consent("t-alpha", "t-beta", "agent-a", self.a, 1, ("pkg",), planned)
        with self.assertRaisesRegex(HarnessError, "scope conflict"):
            self.app.edit("t-beta", "agent-b", self.b, 1, 1, {"scope_paths": planned})
        self.app.consent("t-beta", "t-alpha", "agent-b", self.b, 1, planned, ("pkg",))
        changed = self.app.edit("t-beta", "agent-b", self.b, 1, 1, {"scope_paths": planned})
        self.assertEqual(changed["scope_paths"], list(planned))
        self.assertEqual(self.app.task("t-alpha")["revision"], 1)
        self.app.lease("t-beta", "agent-b", self.b, 1, release=True)
        with self.assertRaisesRegex(HarnessError, "scope conflict"):
            self.app.takeover("t-beta", "agent-c", self.c, "fixture continuation")
        self.assertEqual(self.app.task("t-beta")["lease_epoch"], 1)

    def test_damaged_blob_is_invalid_and_cannot_be_used_for_done(self):
        self.app.snapshot("t-alpha", "agent-a", self.a, 1)
        rec = self.run_evidence()
        self.db.blob_path(rec["artifacts"][0]["sha256"]).write_text("damaged")
        self.assertEqual(self.app.review_view("t-alpha", "agent-a")[3]["criteria"][0]["verdict"], "INVALID")
        self.transition("implementing")
        self.transition("verifying")
        with self.assertRaisesRegex(HarnessError, "NOT_VERIFIED"):
            self.transition("done")

    def test_context_reuses_readonly_builder(self):
        self.assertEqual(self.app.context("t-alpha", "L1")["metrics"]["level"], "L1")
        self.assertEqual(self.app.task("t-alpha")["revision"], 1)


if __name__ == "__main__":
    unittest.main()
