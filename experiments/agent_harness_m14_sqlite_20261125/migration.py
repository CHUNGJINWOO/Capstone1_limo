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


def import_json(store, source):
    root = isolated(source)
    separate(root, store.root)
    if not (root / "tasks").is_dir():
        raise HarnessError("source is not a detached JSON snapshot")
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
    for ev in evidence:
        for art in ev.get("artifacts", []):
            if art.get("ref") == "state":
                archived = staged.get(art["path"])
                if not archived or archived["sha256"] != art.get("sha256"):
                    issues.append(f"{ev['evidence_id']}:state:{art['path']}")
            else:
                # 호스트 작업트리 또는 실차 데이터는 이동도 읽기도 하지 않는다.
                issues.append(f"{ev['evidence_id']}:external-reference")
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
            copy = dict(t, owner_session=None, handoff_status="historical")
            store.revoke(copy)
            c.execute("INSERT INTO tasks VALUES(?,?)", (tid, dump(copy)))
            store.event(c, tid, "harness", "import", {"historical_revision": t["revision"]})
        for ev in evidence:
            if ev["task_id"] not in tasks:
                issues.append(f"{ev['evidence_id']}:unknown-task")
                continue
            c.execute("INSERT INTO evidence(task,id,payload,historical) VALUES(?,?,?,1)",
                      (ev["task_id"], ev["evidence_id"], dump(ev)))
    return dict(archived=len(staged), tasks=len(tasks), evidence=len(evidence), unresolved=sorted(set(issues)))


def archived_file(store, name):
    with store.tx() as c:
        row = c.execute("SELECT hash FROM legacy_files WHERE path=?", (name,)).fetchone()
        if row is None:
            raise HarnessError("historical file not found")
        return store.blob_path(row[0])
