"""두 클라이언트의 합성 이벤트와 실제 Linux 자식 쓰기 경계를 확인한다."""
import json
from pathlib import Path
import shlex
import subprocess
import sys
import unittest
from unittest.mock import patch

import test_profiled
from agent_hook import command_for, handle
from agent_run import execute
from hlib.profile import read
from hlib.state import OwnershipError

HERE = Path(__file__).resolve().parent


def fixture(repo_helper, client):
    repo = Path(repo_helper.projects["example"]["repo"])
    path = repo_helper.root / (client + ".json")
    spec = repo_helper.task("h6-check", ["src/pkg", "experiments"])
    cfg = {"profile": str(HERE / "profiles/example.json"), "host_file": str(repo_helper.host),
           "host_id": "laptop", "agent_id": "h6-agent", "client": client, "task_spec": spec,
           "purpose": "격리 하네스", "check_id": "diff",
           "build_argv": ["/usr/bin/make", "-f", str(repo_helper.root / "Makefile")]}
    path.write_text(json.dumps(cfg))
    return path, repo, cfg


def hooks(settings):
    # 신뢰 설정 자체는 각 클라이언트가 결정한다. 이 함수는 fixture JSON만 준비한다.
    runner = shlex.join(["/usr/bin/python3", "-B", str(HERE / "agent_hook.py"), str(settings)])
    return {"hooks": {event: [{"hooks": [{"type": "command", "command": runner, "timeout": 10}]}]
                      for event in ("SessionStart", "PreToolUse", "PostToolUse", "Stop", "SessionEnd")}}


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.f = test_profiled.ProfileTests()
        self.f.setUp()
        self.addCleanup(self.f.doCleanups)

    def event(self, config, event, **extra):
        return handle(config, dict(cwd=str(self.repo), hook_event_name=event, session_id="fixture-private-id", **extra))

    def start(self, client):
        config, self.repo, cfg = fixture(self.f, client)
        self.event(config, "SessionStart")
        self.state = Path(self.f.projects["example"]["state"])
        task = read(self.state / "tasks/h6-check/task.json")
        return config, cfg, task["owner_session"], task["lease_epoch"]

    def test_claude_lifecycle_and_stale_epoch(self):
        cfg, _, sid, epoch = self.start("claude")
        self.assertEqual(self.event(cfg, "PreToolUse", tool_name="Write", tool_input={"file_path": "src/pkg/new.py"}), {})
        for path in ("../escape", "src/other/file", "AGENTS.md", "src/pkg/AGENTS.md"):
            with self.assertRaises(ValueError):
                self.event(cfg, "PreToolUse", tool_name="Edit", tool_input={"file_path": path})
        self.assertEqual(self.event(cfg, "Stop")["decision"], "block")
        self.assertNotIn("decision", self.event(cfg, "Stop", stop_hook_active=True))
        with self.assertRaises(OwnershipError):
            execute(cfg, sid, epoch + 1, "allocate")
        command = command_for(cfg, sid, epoch, "allocate")
        self.assertEqual(self.event(cfg, "PreToolUse", tool_name="Bash", tool_input={"command": command}), {})
        self.assertEqual(execute(cfg, sid, epoch, "allocate")[1], 0)
        self.assertEqual(execute(cfg, sid, epoch, "verify")[1], 0)
        self.assertEqual(self.event(cfg, "PostToolUse"), {})
        self.assertEqual(self.event(cfg, "Stop"), {})
        self.event(cfg, "SessionEnd")
        task_dir = self.state / "tasks/h6-check"
        self.assertTrue((task_dir / "handoff.md").exists())
        self.assertIsNone(read(task_dir / "task.json")["lease_expires_at"])
        with self.assertRaises((ValueError, RuntimeError)):
            self.event(cfg, "PreToolUse", tool_name="Write", tool_input={"file_path": "src/pkg/new.py"})
        self.assertNotIn("fixture-private-id", (task_dir / "h6-hooks.jsonl").read_text())

    def test_codex_patch_and_unsupported_tools(self):
        cfg, _, _, _ = self.start("codex")
        patch_text = "*** Begin Patch\n*** Add File: src/pkg/new.py\n+x=1\n*** End Patch"
        self.assertEqual(self.event(cfg, "PreToolUse", tool_name="apply_patch", tool_input={"command": patch_text}), {})
        for bad in [patch_text.replace("src/pkg","src/other"),
                    patch_text.replace("*** Add File","*** Delete File"),
                    patch_text.replace("+x=1","*** Move to: src/pkg/moved.py")]:
            with self.assertRaises(ValueError):
                self.event(cfg, "PreToolUse", tool_name="apply_patch", tool_input={"command": bad})
        with self.assertRaises(ValueError):
            self.event(cfg, "PreToolUse", tool_name="Bash", tool_input={"command": "git push"})
        with self.assertRaises(ValueError):
            self.event(cfg, "PreToolUse", tool_name="mcp__filesystem__write_file", tool_input={})

    def test_build_and_subprocess_write_boundary(self):
        config, cfg, sid, epoch = self.start("claude")
        outside = self.f.root / "outside"
        other = self.repo / "src/other"
        other.mkdir()
        scratch = Path(self.f.projects["example"]["build"])
        (scratch / "redirect").symlink_to(other)
        (self.f.root / "Makefile").write_text(
            "all:\n"
            "\tprintf built > \"$$HARNESS_BUILD_DIR/ok\"\n"
            f"\t! /usr/bin/touch {outside}\n"
            f"\t! /usr/bin/touch {other / 'blocked'}\n"
            "\t! /usr/bin/touch \"$$HARNESS_BUILD_DIR/redirect/blocked\"\n"
            "\t! /usr/bin/touch AGENTS.md.extra\n")
        result, rc = execute(config, sid, epoch, "build")
        self.assertEqual(rc, 0, result)
        self.assertTrue(result["protected_execution"])
        self.assertTrue((scratch / "ok").exists())
        self.assertFalse(outside.exists())
        self.assertFalse((other / "blocked").exists())
        # 초기화 오류 시 명령 자체가 시작되지 않는지 별도 출력으로 확인한다.
        (self.f.root / "Makefile").write_text("all:\n\ttouch \"$$HARNESS_BUILD_DIR/unexpected\"\n")
        with patch("agent_run.restrict", side_effect=OSError("fixture")):
            result, rc = execute(config, sid, epoch, "build")
        self.assertEqual((result["status"], result["protected_execution"], rc), ("INIT_FAILED", False, 2))
        self.assertFalse((scratch / "unexpected").exists())
        with patch("agent_run.restrict", side_effect=OSError("fixture")):
            for _ in range(2):
                self.assertEqual(execute(config, sid, epoch, "build")[0]["status"], "INIT_FAILED")
        with self.assertRaisesRegex(ValueError, "재시도 3회"):
            execute(config, sid, epoch, "build")
        cfg["build_argv"] = ["/usr/bin/touch", str(scratch / "unexpected")]
        config.write_text(json.dumps(cfg))
        with self.assertRaises(ValueError):
            execute(config, sid, epoch, "build")


if __name__ == "__main__":
    unittest.main()
