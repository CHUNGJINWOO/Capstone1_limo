"""동결된 JSON 사본을 가져온다. 원문과 조회용 가공 레코드를 분리한다."""
import json
from pathlib import Path

from hlib.state import HarnessError, TASK_ID_RE
from hlib.agents import AGENT_ID_RE

from store import dump, isolated, payload, separate


def inventory(root):
    result = {}
    for path in sorted(root.rglob("*")):
        if path.is_symlink():
            raise HarnessError("migration source contains a symlink")
        if path.is_file():
            st = path.stat()
            result[path.relative_to(root).as_posix()] = (st.st_size, st.st_mtime_ns, st.st_ino)
        elif not path.is_dir():
            raise HarnessError("migration source contains a special file")
    return result


def external_files(manifest):
    """사용자가 준비한 명시 목록만 읽는다. 증거 원문의 repo/abs 경로는 따라가지 않는다."""
    if manifest is None:
        return {}
    leading = Path(manifest).absolute()
    manifest = isolated(leading)
    if leading != manifest:
        raise HarnessError("manifest path must be canonical")
    rows = json.loads(manifest.read_text())
    if not isinstance(rows, list) or any(not isinstance(row, dict)
            or not isinstance(row.get("file"), str) or not isinstance(row.get("evidence_id"), str)
            for row in rows):
        raise HarnessError("invalid external artifact manifest")
    entries = {}
    for row in rows:
        rel = Path(row["file"])
        name = manifest.parent / rel
        if rel.is_absolute() or ".." in rel.parts or name.resolve() != name or not name.is_file():
            raise HarnessError("manifest entries must name regular files inside its directory")
        index = row.get("artifact_index")
        if type(index) is not int or index < 0:
            raise HarnessError("invalid artifact ordinal")
        key = (row["evidence_id"], index)
        if key in entries:
            raise HarnessError("duplicate external artifact manifest key")
        entries[key] = name
    return entries


def import_json(store, source, manifest=None):
    root = isolated(source)
    separate(root, store.root)
    if not (root / "tasks").is_dir():
        raise HarnessError("source is not a detached JSON snapshot")
    source_artifacts = external_files(manifest)
    original = inventory(root)
    staged = {name: store.stage_blob(root / name) for name in original}
    if inventory(root) != original:
        raise HarnessError("source inventory changed during import")

    def read(name):
        return json.loads(store.blob_path(staged[name]["sha256"]).read_bytes())

    tasks, evidence, issues, bindings, agents, resources = {}, [], [], [], [], []
    for name in staged:
        parts = Path(name).parts
        try:
            if len(parts) == 3 and parts[0] == "tasks" and parts[2] == "task.json":
                t = read(name)
                if t.get("task_id") != parts[1] or not TASK_ID_RE.fullmatch(parts[1]):
                    raise ValueError("task id/path mismatch")
                tasks[t["task_id"]] = t
            elif len(parts) == 4 and parts[0] == "tasks" and parts[2] == "evidence" and name.endswith(".json"):
                ev = read(name)
                if ev.get("task_id") != parts[1] or ev.get("evidence_id") != Path(name).stem:
                    raise ValueError("evidence id/path mismatch")
                evidence.append(ev)
            elif name == "identity/bindings.json":
                bindings = read(name)["bindings"]
            elif len(parts) == 2 and parts[0] == "agents" and name.endswith(".json"):
                a = read(name)
                if not AGENT_ID_RE.fullmatch(a["agent_id"]):
                    raise ValueError("invalid agent")
                agents.append(a)
            elif len(parts) == 2 and parts[0] == "resources" and name.endswith(".json"):
                resources.append(read(name))
        except (ValueError, KeyError, TypeError):
            issues.append(name)
    archived_refs = []
    for ev in evidence:
        for ordinal, art in enumerate(ev.get("artifacts", [])):
            key = (ev["evidence_id"], ordinal)
            candidate = None
            if art.get("ref") == "state":
                candidate = staged.get(art["path"])
            elif key in source_artifacts:
                name = source_artifacts.pop(key)
                separate(name, store.root)
                candidate = store.stage_blob(name)
                if candidate["sha256"] != art.get("sha256") or (
                        art.get("bytes") is not None and candidate["bytes"] != art["bytes"]):
                    raise HarnessError(f"external evidence hash/size mismatch for {key}")
            if not candidate or candidate["sha256"] != art.get("sha256") or (
                    art.get("bytes") is not None and candidate["bytes"] != art["bytes"]):
                candidate = None
                issues.append(f"{ev['evidence_id']}:{ordinal}:UNRESOLVED")
            archived_refs.append((ev["task_id"], key, art, candidate))
    if source_artifacts:
        raise HarnessError("external artifact manifest contains unknown or non-external references")
    if inventory(root) != original:
        raise HarnessError("source inventory changed during import")
    with store.tx(True) as c:
        tables = ("tasks", "agents", "bindings", "resources", "legacy_files")
        if any(c.execute(f"SELECT 1 FROM {table} LIMIT 1").fetchone() for table in tables):
            raise HarnessError("import requires a fresh database")
        for name, art in staged.items():
            store.remember(c, art)
            c.execute("INSERT INTO legacy_files VALUES(?,?)", (name, art["sha256"]))
        for a in agents:
            c.execute("INSERT INTO agents VALUES(?,?)", (a["agent_id"], dump(dict(a, current_session=None))))
        for b in bindings:
            key = dump([b["worktree"], b["client"], b.get("instance", "")])
            c.execute("INSERT INTO bindings VALUES(?,?)", (key, dump(b)))
        for resource in resources:
            c.execute("INSERT INTO resources VALUES(?,?)", (resource["resource_id"], dump(resource)))
        for tid, t in tasks.items():
            # 실제 작업트리와 운영 Lease를 격리 환경에서 자동으로 이어받지 않는다.
            copy = dict(t, owner=t.get("owner"), worktree=t.get("worktree"),
                        owner_session=None, handoff_status="historical")
            store.revoke(copy)
            c.execute("INSERT INTO tasks VALUES(?,?)", (tid, dump(copy)))
            event_name = f"tasks/{tid}/events.jsonl"
            if event_name in staged:
                raw = store.blob_path(staged[event_name]["sha256"]).read_bytes()
                for pos, line in enumerate(raw.splitlines(), 1):
                    try:
                        event = json.loads(line)
                        if not isinstance(event, dict):
                            raise ValueError("event must be an object")
                    except (ValueError, UnicodeError):
                        issues.append(f"{event_name}:{pos}:INVALID_EVENT")
                        continue
                    c.execute("INSERT INTO events(task,payload) VALUES(?,?)", (tid, dump(event)))
            store.event(c, tid, "harness", "import", {"historical_revision": t["revision"]})
        for ev in evidence:
            if ev["task_id"] not in tasks:
                issues.append(f"{ev['evidence_id']}:unknown-task")
                continue
            c.execute("INSERT INTO evidence(task,id,payload,historical) VALUES(?,?,?,1)",
                      (ev["task_id"], ev["evidence_id"], dump(ev)))
        for tid, key, descriptor, saved in archived_refs:
            if tid not in tasks:
                continue
            if saved:
                store.remember(c, saved)
            c.execute("INSERT INTO historical_artifacts VALUES(?,?,?,?)",
                      (*key, dump(descriptor), saved["sha256"] if saved else None))
        summary = dict(archived=len(staged), tasks=len(tasks), evidence=len(evidence),
                       unresolved=sorted(set(issues)))
        c.execute("INSERT INTO metadata VALUES(?,?)", ("import_summary", dump(summary)))
    return summary


def archived_artifact(store, eid, ordinal):
    from hlib.common import sha256_file
    with store.tx() as c:
        row = c.execute("SELECT descriptor,hash FROM historical_artifacts WHERE evidence=? AND ordinal=?",
                        (eid, ordinal)).fetchone()
    if not row or not row[1]:
        raise HarnessError("historical evidence artifact is unresolved")
    path = store.blob_path(row[1])
    if path.is_symlink() or not path.is_file() or sha256_file(path) != row[1]:
        raise HarnessError("historical evidence blob failed integrity validation")
    return dict(source=json.loads(row[0]), sha256=row[1], path=str(path))



def archived_file(store, name):
    with store.tx() as c:
        row = c.execute("SELECT hash FROM legacy_files WHERE path=?", (name,)).fetchone()
        if row is None:
            raise HarnessError("historical file not found")
    from hlib.common import sha256_file
    path = store.blob_path(row[0])
    if path.is_symlink() or not path.is_file() or sha256_file(path) != row[0]:
        raise HarnessError("historical file failed integrity validation")
    return path
