"""운영 상태 대신 임시 Git 프로젝트 두 개에서 프로파일과 파일 쓰기 경계를 시험한다."""
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import subprocess
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

from test_harness_m1 import sh
from hlib.profile import Profile
from hlib.state import Registry
from types import SimpleNamespace
from profiled import allocate

HERE = Path(__file__).resolve().parent


class ProfileTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.projects = {}
        for project in ("example", "capstone1"):
            roots = {k: self.root / project / k for k in ("repo", "state", "build", "cache", "runtime")}
            for directory in roots.values():
                directory.mkdir(parents=True)
            repo = roots["repo"]
            for rel in ("src/pkg", "scripts/distributed", "experiments", "reports", "evidence"):
                (repo / rel).mkdir(parents=True)
            (repo / "src/pkg/file").write_text("a\n")
            (repo / "scripts/distributed/fixture").write_text("a\n")
            (repo / "AGENTS.md").write_text("# 정책\n")
            sh(repo, "init", "-q")
            sh(repo, "add", ".")
            sh(repo, "-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid", "commit", "-qm", "fixture")
            self.projects[project] = {k: str(v) for k, v in roots.items()}
        self.host = self.root / "host.json"
        self.host.write_text(json.dumps({"schema_version": 1, "host_id": "laptop", "projects": self.projects}))

    def cli(self, *args, project="example", rc=0, opts=()):
        # 같은 흐름을 설치된 진입점으로도 검증할 수 있게 한다.
        installed = os.environ.get("HARNESS_PROFILE_TEST_CLI")
        launch = [installed] if installed else [sys.executable, "-B", str(HERE / "profiled.py")]
        profiles = Path(os.environ.get("HARNESS_PROFILE_TEST_DATA", HERE / "profiles"))
        cmd = [*launch, "--profile", str(profiles / f"{project}.json"),
               "--host-file", str(self.host), "--host-id", "laptop", *opts, *args]
        result = subprocess.run(cmd, text=True, capture_output=True, timeout=20)
        if rc is not None:
            self.assertEqual(result.returncode, rc, result.stderr + result.stdout)
        return result

    def agent(self, name, project):
        self.cli("agent", "register", name, "--name", name, "--provider", "fixture", "--client", "fixture", project=project)
        return json.loads(self.cli("agent", "session-start", name, project=project).stdout)["session_id"]

    def task(self, name, scopes):
        spec = self.root / f"{name}.json"
        spec.write_text(json.dumps({"task_id": name, "title": "검증", "goal": "격리 검증", "scope_paths": scopes,
                                    "criteria": [{"id": "c1", "description": "diff", "accept_levels": ["unit"]}],
                                    "test_commands": [{"id": "diff", "argv": ["git", "diff", "--check"], "criteria": ["c1"],
                                                       "level": "unit", "timeout_s": 5}]}))
        return str(spec)

    def test_profile_cross_project_and_policy(self):
        self.cli("check")
        self.cli("check", project="capstone1")
        self.cli("task", "list")
        marker = Path(self.projects["example"]["state"]) / "profile.json"
        marker_data = json.loads(marker.read_text())
        marker_data["profile_sha256"] = "invalid"
        marker.write_text(json.dumps(marker_data))
        self.cli("task", "list", rc=2)
        cfg = json.loads(self.host.read_text())
        cfg["projects"]["capstone1"]["state"] = self.projects["example"]["state"]
        self.host.write_text(json.dumps(cfg))
        self.cli("check", rc=2)

    def test_capstone_flow_and_legacy_restore(self):
        project = "capstone1"
        sid = self.agent("agent-a", project)
        opts = ("--session", sid, "--epoch", "1")
        self.cli("identity", "bind", "--agent-id", "agent-a", "--client", "unknown", project=project)
        resolved = json.loads(self.cli("identity", "show", project=project).stdout)
        self.assertEqual(resolved["resolved"]["agent_id"], "agent-a")
        self.cli("task", "create", "--spec", self.task("dist-check", ["scripts/distributed", "experiments"]),
                 "--agent", "agent-a", "--session", sid, project=project)
        self.cli("task", "show", "dist-check", rc=3)
        self.cli("snapshot", "dist-check", "--agent", "agent-a", opts=opts, project=project)
        alloc = ("allocate", "experiment", "--task", "dist-check", "--agent", "agent-a", "--session", sid,
                 "--epoch", "1", "--purpose", "분산 설정 검증")
        result = json.loads(self.cli(*alloc, project=project).stdout)
        self.assertIn("EXPERIMENT", result["resource"]["labels"])
        path = Path(self.projects[project]["repo"]) / result["path"] / "manifest.json"
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), result["manifest_sha256"])
        manifest = json.loads(path.read_text())
        self.assertEqual(manifest["verification_at_creation"], result["resource"]["verification"])
        self.assertEqual(manifest["lifecycle_at_creation"], result["resource"]["lifecycle"])
        self.assertEqual(manifest["resource_type"], result["resource"]["type"])
        self.assertEqual(manifest["run_id"], result["run_id"])
        self.assertEqual(manifest["allowed_directory"], "experiments")
        self.assertRegex(manifest["head_at_creation"], r"^[0-9a-f]{40}$")
        self.cli(*alloc, project=project, rc=2)
        self.assertIn(result["path"], self.cli("resource", "search", "--text", "분산 설정", project=project).stdout)
        self.cli("evidence", "run", "dist-check", "--agent", "agent-a", "--cmd", "diff", "--session", sid, opts=opts, project=project)
        self.cli("verify", "dist-check", "--agent", "agent-a", opts=opts, project=project)
        self.cli("postflight", "dist-check", "--agent", "agent-a", opts=opts, project=project)
        self.cli("handoff", "dist-check", "--agent", "agent-a", opts=opts, project=project)
        self.cli("task", "release", "dist-check", "--agent", "agent-a", "--session", sid, "--epoch", "1", project=project)
        # 후보 상태를 다른 디렉터리에 복원해 기존 CLI가 읽을 수 있는지 확인한다.
        restored = self.root / "legacy-restored"
        shutil.copytree(self.projects[project]["state"], restored)
        legacy_path = Path(os.environ.get("HARNESS_LEGACY_CLI", HERE / "harness.py"))
        for cmd in [("task", "list"), ("task", "show", "dist-check"), ("resource", "check"), ("task", "show", "absent")]:
            profiled = self.cli(*cmd, project=project, rc=None)
            legacy = subprocess.run([sys.executable, "-B", str(legacy_path), "--repo",
                                     self.projects[project]["repo"], "--state-dir", str(restored), *cmd],
                                    text=True, capture_output=True)
            self.assertEqual(profiled.returncode, legacy.returncode)
            self.assertEqual(profiled.stdout, legacy.stdout)

    def test_concurrent_owner_and_fencing(self):
        a, b = (self.agent(name, "example") for name in ("agent-a", "agent-b"))
        cmds = [("task", "create", "--spec", self.task(name, [path]), "--agent", actor, "--session", sid)
                for (name, path, actor, sid) in [("alpha", "src", "agent-a", a), ("beta", "src/pkg", "agent-b", b)]]
        with concurrent.futures.ThreadPoolExecutor(2) as pool:
            rc = list(pool.map(lambda argv: self.cli(*argv, rc=None).returncode, cmds))
        self.assertEqual(sorted(rc), [0, 2])
        task, owner, sid = ("alpha", "agent-a", a) if rc[0] == 0 else ("beta", "agent-b", b)
        update = ("task", "update", task, "--agent", owner, "--session", sid, "--rev", "1", "--set-json", '{"notes":"fixture"}')
        self.cli(*update, "--epoch", "9", rc=2)
        self.cli(*update, "--epoch", "1")
        state = Path(self.projects["example"]["state"]) / "tasks" / task / "task.json"
        payload = json.loads(state.read_text())
        payload["lease_expires_at"] = "2000-01-01T00:00:00+00:00"
        state.write_text(json.dumps(payload))
        self.cli("task", "heartbeat", task, "--agent", owner, "--session", sid, "--epoch", "1", rc=2)
        other, other_sid = ("agent-b", b) if owner == "agent-a" else ("agent-a", a)
        self.cli("task", "takeover", task, "--agent", other, "--session", other_sid, "--reason", "격리 만료 시험")
        self.cli("task", "heartbeat", task, "--agent", other, "--session", other_sid, "--epoch", "1", rc=2)
        self.cli("agent", "session-end", other_sid, "--reason", "격리 종료")
        self.cli("task", "heartbeat", task, "--agent", other, "--session", other_sid, "--epoch", "2", rc=2)

    def test_relative_and_symlink_and_protected(self):
        profile = Profile(HERE / "profiles/example.json", self.host, "laptop")
        for path in ["src/../../outside", "AGENTS.md", "/tmp/outside"]:
            with self.subTest(path=path), self.assertRaises(ValueError):
                profile.check(path, write=True)
        profile.check("src/pkg/file", write=True)
        (profile.repo / "src/link").symlink_to(self.root)
        with self.assertRaises(ValueError):
            profile.check("src/link/file", write=True)

    def test_link_swap_after_managed_path_check(self):
        # 검사 이후 루트 FD를 얻는 순간 중간 폴더를 외부 링크로 바꾼다.
        sid = self.agent("agent-a", "example")
        self.cli("task", "create", "--spec", self.task("link-race", ["experiments"]),
                 "--agent", "agent-a", "--session", sid)
        profile = Profile(HERE / "profiles/example.json", self.host, "laptop")
        outside = self.root / "outside"
        outside.mkdir()
        original = os.open

        def swap(path, *args, **kwargs):
            opened = original(path, *args, **kwargs)
            if path == profile.repo:
                directory = profile.repo / "experiments"
                directory.rename(profile.repo / "original-experiments")
                directory.symlink_to(outside)
            return opened

        args = SimpleNamespace(task="link-race", agent="agent-a", session=sid, epoch=1,
                               kind="experiment", purpose="링크 교체 검증", new_reason=None,
                               replaces=None, depends_on=[])
        reg = Registry(profile.state, profile.repo)
        with patch("profiled.os.open", swap), self.assertRaises(OSError):
            allocate(profile, reg, args)
        self.assertEqual(list(outside.iterdir()), [])

    def test_os_write_and_child_inheritance(self):
        mapping = self.projects["example"]
        allowed = [mapping[k] for k in ("cache", "runtime", "build")] + [str(Path(mapping["repo"]) / "src/pkg")]
        other_repo = self.projects["capstone1"]["repo"]
        payload = """
import pathlib, subprocess, sys
from hlib.write_sandbox import restrict
roots, outside, theirs, neighboring = sys.argv[1:5], *sys.argv[5:8]
try:
    restrict(roots)
except OSError as err:
    print(err)
    raise SystemExit(77)
for root in roots:
    (pathlib.Path(root)/'created').write_text('ok')
probe = 'from pathlib import Path; import sys; Path(sys.argv[1]).write_text("bad")'
for path in (outside, theirs, neighboring, str(pathlib.Path(roots[0])/'link'/'blocked')):
    p = subprocess.run([sys.executable, '-c', probe, path], capture_output=True)
    assert p.returncode and b'PermissionError' in p.stderr, p
"""
        (Path(allowed[0]) / "link").symlink_to(self.root)
        result = subprocess.run([sys.executable, "-B", "-c", payload, *allowed, str(self.root / "out"),
                                 str(Path(other_repo) / "AGENTS.md"), str(Path(mapping["repo"]) / "reports/blocked")], cwd=HERE, capture_output=True, text=True)
        if result.returncode == 77:
            self.skipTest(result.stdout)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.root / "blocked").exists())


if __name__ == "__main__":
    unittest.main()
