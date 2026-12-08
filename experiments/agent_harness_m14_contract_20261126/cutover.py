"""격리 전환 조정기. 실행 파일 선택과 동결·복구를 같은 전환 잠금으로 보호한다."""
import argparse
import fcntl
import hashlib
import json
import os
import subprocess
import sys
import sqlite3
import uuid
from pathlib import Path

import harness_sqlite
from hlib.common import atomic_write_json, fsync_dir, sha256_file
from hlib.state import HarnessError
from migration import inventory
from store import Store, isolated, separate

TOMBSTONE = "JSON writer retired for this isolated cutover\n"


def fingerprint(root):
    return {name: sha256_file(root / name) for name in inventory(root)}


def fixture_repo(value, root):
    repo = isolated(value)
    separate(repo, root)
    result = subprocess.run(["git", "-C", str(repo), "rev-parse", "--path-format=absolute",
                             "--show-toplevel", "--git-common-dir"], check=True, capture_output=True, text=True)
    top, common = result.stdout.splitlines()
    if Path(top).resolve() != repo:
        raise HarnessError("route requires a dedicated temporary worktree root")
    separate(isolated(common), root)
    return repo


def default_legacy(repo, controller):
    from hlib.common import default_state_dir
    location = default_state_dir(fixture_repo(repo, controller))
    if location.is_symlink():
        raise HarnessError("legacy state path must not be a symlink")
    location = isolated(location)
    separate(location, controller)
    return location


def dispatch(args):
    root = isolated(args.root)
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    lock = root / ".cutover.lock"
    marker = root / "selector.json"
    legacy = root / "legacy"
    archive = root / "legacy-frozen"
    target = root / "sqlite"
    if any(p.is_symlink() for p in (lock, marker, legacy, archive, target)):
        raise HarnessError("controller paths must not be symlinks")
    with lock.open("a+") as stream:
        fcntl.flock(stream, fcntl.LOCK_SH if args.action == "route" else fcntl.LOCK_EX)
        phase = json.loads(marker.read_text()) if marker.exists() else {"mode": "unconfigured"}

        selected = phase.get("legacy_path")
        if args.action == "init" and args.default_legacy:
            selected = str(default_legacy(args.repo, root))
        if selected:
            candidate = Path(selected)
            if candidate.is_symlink():
                raise HarnessError("legacy state path must not be a symlink")
            legacy = isolated(candidate)
            separate(legacy, root)
            if legacy.parent.stat().st_dev != root.stat().st_dev:
                raise HarnessError("freeze requires same-filesystem archive and legacy root")

        def save(mode, **fields):
            data = {"mode": mode, **fields}
            if selected:
                data["legacy_path"] = selected
            atomic_write_json(marker, data)

        if args.action == "init":
            if phase["mode"] != "unconfigured" or not (legacy / "tasks").is_dir() or archive.exists():
                raise HarnessError("init requires a fresh controller and an isolated legacy copy")
            save("json")
        elif args.action == "freeze":
            if phase["mode"] != "json" or not args.writers_drained:
                raise HarnessError("stop all legacy writers and provide --writers-drained")
            expected = fingerprint(legacy)
            save("freezing", files=expected)
            os.rename(legacy, archive)
            fsync_dir(legacy.parent)
            fsync_dir(root)
            # 남아 있는 구버전 호출의 정상 디렉터리 초기화를 막는다. 같은 UID의 직접 쓰기는 별개다.
            if legacy.exists():
                raise HarnessError("legacy path changed during freeze")
            with legacy.open("x") as out:
                out.write(TOMBSTONE)
                out.flush()
                os.fsync(out.fileno())
            fsync_dir(legacy.parent)
            if fingerprint(archive) != expected:
                raise HarnessError("archive changed during freeze; keep routing paused")
            save("frozen", files=expected)
        elif args.action == "activate":
            if phase["mode"] != "frozen" or not legacy.is_file() or legacy.is_symlink() or legacy.read_text() != TOMBSTONE:
                raise HarnessError("activation requires a frozen legacy root and its tombstone")
            db = Store(target)
            if not db.check()["ok"] or fingerprint(archive) != phase["files"]:
                raise HarnessError("migration or archive validation failed")
            with db.tx() as c:
                archived = dict(c.execute("SELECT path,hash FROM legacy_files"))
                if archived != phase["files"] or not db.meta(c, "import_summary"):
                    raise HarnessError("SQLite does not contain the exact frozen copy")
                if c.execute("SELECT 1 FROM sessions UNION ALL SELECT 1 FROM runs LIMIT 1").fetchone():
                    raise HarnessError("activation needs a fresh import; smoke-test a separate restore")
                generation = db.meta(c, "generation")
            save("sqlite", generation=generation, manifest=hashlib.sha256(
                json.dumps(archived, sort_keys=True).encode()).hexdigest())
        elif args.action == "abort":
            if phase["mode"] not in ("freezing", "frozen", "aborting"):
                raise HarnessError("JSON rollback is allowed only before SQLite activation")
            expected = phase["files"]
            if not archive.exists():
                if (phase["mode"] not in ("freezing", "aborting") or not legacy.is_dir()
                        or fingerprint(legacy) != expected):
                    raise HarnessError("missing preserved JSON archive")
            else:
                if fingerprint(archive) != expected:
                    raise HarnessError("archive changed; automatic rollback refused")
                if legacy.exists() and (legacy.is_symlink() or not legacy.is_file() or legacy.read_text() != TOMBSTONE):
                    raise HarnessError("unexpected legacy root; automatic rollback refused")
                save("aborting", files=expected)
                if legacy.exists():
                    legacy.unlink()
                os.rename(archive, legacy)
                fsync_dir(legacy.parent)
                fsync_dir(root)
            save("json")
        elif args.action == "recover":
            if phase["mode"] != "sqlite" or not args.accept_backup_point:
                raise HarnessError("recovery requires activated SQLite and --accept-backup-point")
            backup = Store(isolated(args.backup))
            separate(backup.root, root)
            if not backup.check()["ok"]:
                raise HarnessError("backup validation failed")
            with backup.tx() as c:
                archived = dict(c.execute("SELECT path,hash FROM legacy_files"))
                manifest = hashlib.sha256(json.dumps(archived, sort_keys=True).encode()).hexdigest()
                if phase["manifest"] != manifest or not backup.meta(c, "import_summary"):
                    raise HarnessError("backup belongs to a different cutover")
            backend = "sqlite-recovered-" + uuid.uuid4().hex
            restored = backup.backup(root / backend)
            restored.rotate_generation()
            if not restored.check()["ok"]:
                raise HarnessError("restored backup validation failed")
            with restored.tx() as c:
                generation = restored.meta(c, "generation")
            save("sqlite", generation=generation, manifest=manifest, backend=backend,
                 previous_backend=phase.get("backend", "sqlite"))
        elif args.action == "route":
            mode = phase["mode"]
            if mode not in ("json", "sqlite"):
                raise HarnessError("writes and routed reads are paused during the cutover")
            repo = fixture_repo(args.repo, root)
            if selected and default_legacy(repo, root) != legacy:
                raise HarnessError("worktree does not share the selected legacy root")
            command = args.command
            if command[:1] == ["--"]:
                command = command[1:]
            if not command or command[0].startswith("-") or any(
                    x.split("=")[0] in ("--repo", "--state-dir", "--client-version") for x in command):
                raise HarnessError("route requires one command without backend overrides")
            if command[0] in ("db", "legacy"):
                raise HarnessError("maintenance commands require the explicit SQLite administration CLI")
            if mode == "sqlite":
                target = root / phase.get("backend", "sqlite")
                with Store(target).tx() as c:
                    if Store.meta(c, "generation") != phase["generation"]:
                        raise HarnessError("selected SQLite generation changed")
                entry = Path(harness_sqlite.__file__)
                forwarded = ["--repo", str(repo), "--state-dir", str(target)]
            else:
                if not legacy.is_dir() or legacy.is_symlink():
                    raise HarnessError("legacy root is unavailable")
                entry = harness_sqlite.BASE / "scripts/agent_harness/harness.py"
                forwarded = ["--repo", str(repo), "--state-dir", str(legacy)]
                if command[0] == "preflight":
                    # 공용 경로를 열지 않는 동일 M0 검사를 두 단계에서 사용한다.
                    entry = Path(harness_sqlite.__file__)
            if args.json:
                forwarded.append("--json")
            # POSIX lock FD를 자식도 보유한다. launcher가 죽어도 실행 중에는 freeze가 기다린다.
            return subprocess.run([sys.executable, "-B", str(entry), *forwarded, *command],
                                  pass_fds=(stream.fileno(),)).returncode
        print(marker.read_text().strip() if marker.exists() else json.dumps(phase))
        return 0


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", required=True)
    p.add_argument("--repo", default=".")
    p.add_argument("--json", action="store_true")
    sub = p.add_subparsers(dest="action", required=True)
    sub.add_parser("init").add_argument("--default-legacy", action="store_true")
    for name in ("status", "activate", "abort"):
        sub.add_parser(name)
    sub.add_parser("freeze").add_argument("--writers-drained", action="store_true")
    recovery = sub.add_parser("recover")
    recovery.add_argument("--backup", required=True)
    recovery.add_argument("--accept-backup-point", action="store_true")
    sub.add_parser("route").add_argument("command", nargs=argparse.REMAINDER)
    try:
        return dispatch(p.parse_args())
    except (HarnessError, OSError, ValueError, sqlite3.Error, subprocess.SubprocessError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
