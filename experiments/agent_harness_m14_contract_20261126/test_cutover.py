"""독립 검토의 전환 차단 항목을 임시 저장소에서 재검증한다."""
import fcntl
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from test_sqlite import HERE, LEGACY, make_repo, spec, Candidate, Store
from migration import archived_artifact, archived_file, import_json
from hlib.state import HarnessError


class CutoverTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="m14-cutover-test-")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.repo = make_repo(self.root)
        self.control = self.root / "controller"
        self.legacy = self.control / "legacy"
        self.tdir = self.legacy / "tasks/t-alpha"
        (self.tdir / "evidence").mkdir(parents=True)
        (self.tdir / "task.json").write_text(json.dumps(dict(
            spec(), revision=1, lease_epoch=1, owner="agent-a", worktree=str(self.repo),
            state="proposed", owner_session="old", created_by="agent-a")))
        (self.tdir / "events.jsonl").write_bytes(b'{"type":"create","revision":1}\n')

    def cli(self, entry, args, *, code=0, env=None, cwd=None):
        process = subprocess.run([sys.executable, "-B", str(entry), *map(str, args)], cwd=cwd,
                                 env=env, capture_output=True, text=True, timeout=12)
        self.assertEqual(process.returncode, code, process.stdout + process.stderr)
        return process

    def cut(self, *args, code=0, env=None):
        return self.cli(HERE / "cutover.py", ["--root", self.control, "--repo", self.repo, *args],
                        code=code, env=env)

    def sql(self, root, *args, code=0, env=None):
        return self.cli(HERE / "harness_sqlite.py", ["--repo", self.repo, "--state-dir", root, *args],
                        code=code, env=env)

    def freeze(self):
        self.cut("init")
        self.cut("freeze", "--writers-drained")
        return self.control / "legacy-frozen"

    def activated(self):
        archive = self.freeze()
        store = Store.init(self.control / "sqlite")
        import_json(store, archive)
        self.cut("activate")
        return store

    def add_external_record(self, *, kind="repo", contents=b"original failure log\n"):
        path = self.root / "selected-attachment"
        path.write_bytes(contents)
        descriptor = dict(ref=kind, path="reports/result.md" if kind == "repo" else "/do-not-read/demo",
                          sha256=hashlib.sha256(contents).hexdigest(), bytes=len(contents))
        ev = dict(task_id="t-alpha", evidence_id="old-failure", status="FAIL", artifacts=[descriptor])
        (self.tdir / "evidence/old-failure.json").write_text(json.dumps(ev))
        manifest = self.root / "manifest.json"
        manifest.write_text(json.dumps([dict(evidence_id="old-failure", artifact_index=0, file=path.name)]))
        return path, manifest, descriptor

    def test_legacy_writer_normal_path_falls_closed_after_freeze(self):
        self.cut("init")
        self.cut("route", "task", "list")
        self.cut("freeze", code=2)
        self.cut("freeze", "--writers-drained")
        self.cut("route", "task", "list", code=2)
        rejected = subprocess.run([sys.executable, "-B", str(LEGACY / "harness.py"), "--repo", str(self.repo),
                                   "--state-dir", str(self.legacy), "task", "list"], capture_output=True, text=True)
        self.assertNotEqual(rejected.returncode, 0)
        self.assertTrue(self.legacy.is_file())
        self.assertFalse((self.legacy / "tasks").exists())

    def test_freeze_waits_until_guarded_writer_lock_released(self):
        self.cut("init")
        cmd = [sys.executable, "-B", str(HERE / "cutover.py"), "--root", str(self.control),
               "freeze", "--writers-drained"]
        with (self.control / ".cutover.lock").open() as guard:
            fcntl.flock(guard, fcntl.LOCK_SH)
            with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as worker:
                try:
                    with self.assertRaises(subprocess.TimeoutExpired):
                        worker.communicate(timeout=0.25)
                    self.assertTrue(self.legacy.is_dir())
                finally:
                    fcntl.flock(guard, fcntl.LOCK_UN)
                    stdout, stderr = worker.communicate(timeout=6)
                self.assertEqual(worker.returncode, 0, stderr)
                self.assertEqual(json.loads(stdout)["mode"], "frozen")

    def test_abort_preserves_legacy_bytes_before_activation(self):
        baseline = (self.tdir / "task.json").read_bytes()
        self.freeze()
        self.cut("abort")
        self.assertEqual((self.tdir / "task.json").read_bytes(), baseline)
        self.cut("route", "task", "show", "t-alpha")

    def test_abort_recovers_interrupted_selector_with_no_archive(self):
        self.freeze()
        self.cut("abort")
        marker = self.control / "selector.json"
        from cutover import fingerprint
        marker.write_text(json.dumps(dict(mode="freezing", files=fingerprint(self.legacy))))
        self.cut("route", "task", "list", code=2)
        self.cut("abort")
        self.assertEqual(json.loads(marker.read_text())["mode"], "json")

    def test_activate_checks_exact_archive_and_prevents_json_fallback(self):
        archive = self.freeze()
        store = Store.init(self.control / "sqlite")
        import_json(store, archive)
        original = archive / "tasks/t-alpha/task.json"
        data = original.read_bytes()
        original.write_bytes(data + b"\n")
        self.cut("activate", code=2)
        original.write_bytes(data)
        self.cut("activate")
        self.cut("abort", code=2)
        history = json.loads(self.cut("route", "task", "show", "t-alpha", "--events").stdout)
        self.assertEqual([e["type"] for e in history["events"]], ["create", "import"])
        store.file.unlink()  # 임시 파일을 잃어도 원본 JSON으로 재라우팅하지 않는다.
        self.cut("route", "task", "list", code=2)
        self.assertTrue(self.legacy.is_file())

    def test_sqlite_forward_recovery_keeps_previous_database(self):
        store = self.activated()
        backup = store.backup(self.root / "backup")
        self.cut("recover", "--backup", backup.root, code=2)
        self.cut("recover", "--backup", backup.root, "--accept-backup-point")
        phase = json.loads((self.control / "selector.json").read_text())
        self.assertTrue(store.file.exists())
        with store.tx() as c:
            self.assertNotEqual(phase["generation"], store.meta(c, "generation"))
        self.cut("route", "task", "list")

    def test_external_missing_persists_and_blocks_activation(self):
        self.add_external_record()
        archive = self.freeze()
        store = Store.init(self.control / "sqlite")
        self.assertEqual(import_json(store, archive)["unresolved"], ["old-failure:0:UNRESOLVED"])
        self.assertEqual(store.check()["unresolved_artifacts"], [("old-failure", 0)])
        self.sql(store.root, "db", "check", code=2)
        self.cut("activate", code=2)

    def test_repo_and_absolute_refs_use_immutable_manifest_copy(self):
        for kind in ("repo", "abs"):
            with self.subTest(kind=kind):
                path, manifest, descriptor = self.add_external_record(kind=kind)
                root = Store.init(self.root / f"db-{kind}")
                self.assertEqual(import_json(root, self.legacy, manifest)["unresolved"], [])
                backup = root.backup(self.root / f"backup-{kind}")
                restored = backup.backup(self.root / f"restored-{kind}")
                restored.rotate_generation()
                expected = path.read_bytes()
                path.unlink()
                art = archived_artifact(restored, "old-failure", 0)
                self.assertEqual(art["source"], descriptor)
                self.assertEqual(Path(art["path"]).read_bytes(), expected)
                self.assertIn(b'"FAIL"', archived_file(restored, "tasks/t-alpha/evidence/old-failure.json").read_bytes())

    def test_check_detects_imported_record_count_drift(self):
        self.add_external_record()
        store = Store.init(self.root / "db")
        import_json(store, self.legacy)
        with store.tx(True) as c:
            c.execute("DELETE FROM historical_artifacts")
            c.execute("DELETE FROM evidence")
        result = store.check()
        self.assertTrue(result["import_count_mismatch"])
        self.assertFalse(result["ok"])

    def test_external_mismatch_or_escape_is_refused(self):
        path, manifest, _ = self.add_external_record()
        db = Store.init(self.root / "db")
        path.write_bytes(b"changed")
        with self.assertRaisesRegex(HarnessError, "hash/size mismatch"):
            import_json(db, self.legacy, manifest)
        self.assertFalse(db.check()["import_summary"])
        rows = json.loads(manifest.read_text())
        rows[0]["file"] = "../outside"
        manifest.write_text(json.dumps(rows))
        with self.assertRaisesRegex(HarnessError, "inside"):
            import_json(db, self.legacy, manifest)

    def test_check_refuses_damaged_historical_blob(self):
        _, manifest, _ = self.add_external_record()
        store = Store.init(self.root / "db")
        import_json(store, self.legacy, manifest)
        path = Path(archived_artifact(store, "old-failure", 0)["path"])
        path.write_text("corrupt")
        self.assertFalse(store.check()["ok"])
        with self.assertRaisesRegex(HarnessError, "integrity"):
            archived_artifact(store, "old-failure", 0)

    def test_legacy_commands_and_session_adapter(self):
        store = self.activated()
        root = store.root
        def s(*args, **kwargs):
            return self.sql(root, *args, **kwargs)
        s("agent", "register", "agent-a", "--name", "Fixture", "--provider", "Test", "--client", "codex",
          "--model", "fixture-model", "--scopes", "pkg")
        s("identity", "bind", "--agent-id", "agent-a", "--client", "codex", "--instance", "fixture")
        env = dict(os.environ, HARNESS_CLIENT="codex", HARNESS_INSTANCE="fixture")
        env.pop("HARNESS_AGENT_ID", None)
        env.pop("HARNESS_SESSION_ID", None)
        self.assertEqual(json.loads(s("identity", "show", env=env).stdout)["resolved"]["agent_id"], "agent-a")
        started = json.loads(s("start", env=env).stdout)
        self.assertEqual(started["status"], "OK")
        env["HARNESS_SESSION_ID"] = started["session_id"]
        s("agent", "update", "agent-a", "--set-json", '{"effort":"high"}', env=env)
        s("agent", "status", "agent-a", "RUNNING", "--reason", "fixture", env=env)
        self.assertEqual(json.loads(s("agent", "show", "agent-a").stdout)["agent"]["effort"], "high")
        self.assertEqual(len(json.loads(s("agent", "list").stdout)), 1)
        s("agent", "heartbeat", started["session_id"], "--task", "t-alpha")
        s("task", "takeover", "t-alpha", "--agent", "agent-a", "--reason", "isolated import", env=env)
        empty = dict(env)
        empty.pop("HARNESS_SESSION_ID")
        self.assertIn("from this client's start", s("snapshot", "t-alpha", "--agent", "agent-a",
                                                  code=2, env=empty).stderr)
        s("snapshot", "t-alpha", "--agent", "agent-a", "--epoch", "2", env=env)
        result = json.loads(s("task", "approve", "t-alpha", "--agent", "agent-a", "--action", "example",
                              "--user-quote", "fixture", "--epoch", "2", env=env).stdout)
        self.assertTrue(result["advisory_only"])
        s("context", "t-alpha", "--metrics-only", "--budget", "10000")
        s("agent", "session-end", started["session_id"], "--reason", "fixture")
        self.assertIn("active registered session", s("task", "heartbeat", "t-alpha", "--agent", "agent-a", "--epoch", "2",
                                                     code=2, env=env).stderr)
        self.assertEqual(json.loads(s("identity", "unbind", "--agent-id", "agent-a").stdout)["removed"], 1)

    def test_client_hook_and_readonly_preflight_skills(self):
        store = self.activated()
        store.register("agent-a", {"name": "Fixture"})
        result = self.cut("route", "start", "--agent", "agent-a", "--hook", "claude")
        self.assertEqual(json.loads(result.stdout)["hookSpecificOutput"]["hookEventName"], "SessionStart")
        self.assertEqual(json.loads(self.cut("route", "skills", "dev_preflight").stdout)["id"], "dev_preflight")
        preflight = self.cut("route", "preflight", "--agent", "agent-a", "--task-id", "t-alpha",
                             "--skip-ros", "--json")
        self.assertIn("checks", json.loads(preflight.stdout))

    def test_bash_adapter_establishes_session_in_same_shell(self):
        store = self.activated()
        store.register("agent-a", {"name": "Fixture"})
        result = subprocess.run(
            ["bash", "-c", 'set -e; source "$1" agent-a codex "$2"; harness start; '
             'harness task takeover t-alpha --agent agent-a --reason fixture; '
             'harness task heartbeat t-alpha --agent agent-a --epoch 2',
             "fixture", str(HERE / "agent_env.sh"), str(self.control)],
            cwd=self.repo, capture_output=True, text=True, timeout=12)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('"lease_epoch": 2', result.stdout)


if __name__ == "__main__":
    unittest.main()
