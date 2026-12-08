#!/usr/bin/env python3
"""기존 CLI 명령의 격리 후보. 운영 하네스의 기본 경로를 사용하지 않는다."""
import argparse
import json
import os
import sqlite3
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(BASE / "scripts/agent_harness"))

from hlib.identity import detect_client, external_session_key, safe_env
from hlib.state import HarnessError

from candidate import Candidate
from migration import archived_file, import_json
from store import CLIENT, Store, dump, isolated, separate


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--state-dir", required=True)
    p.add_argument("--repo")
    p.add_argument("--json", action="store_true")
    p.add_argument("--client-version", default=CLIENT)
    roots = p.add_subparsers(dest="cmd", required=True)

    def group(name):
        return roots.add_parser(name).add_subparsers(dest="mode", required=True)

    def auth(q, *, epoch=True):
        q.add_argument("--agent", required=True)
        q.add_argument("--session", required=True)
        if epoch:
            q.add_argument("--epoch", required=True, type=int)

    db = group("db")
    db.add_parser("init")
    db.add_parser("check")
    db.add_parser("reconcile")
    db.add_parser("backup").add_argument("--target", required=True)
    db.add_parser("restore").add_argument("--target", required=True)
    legacy = group("legacy")
    legacy.add_parser("import").add_argument("--source", required=True)
    legacy.add_parser("file").add_argument("path")
    agent = group("agent")
    x = agent.add_parser("register")
    x.add_argument("id")
    for field in ("name", "provider", "client"):
        x.add_argument("--" + field, required=True)
    auth(agent.add_parser("session-end"), epoch=False)
    identity = group("identity")
    x = identity.add_parser("bind")
    x.add_argument("--agent-id", required=True)
    x.add_argument("--client", required=True)
    x = roots.add_parser("start")
    x.add_argument("--agent")
    x.add_argument("--force-new-session", action="store_true")
    task = group("task")
    task.add_parser("list")
    x = task.add_parser("show")
    x.add_argument("id")
    x.add_argument("--events", action="store_true")
    x = task.add_parser("create")
    x.add_argument("--spec", required=True)
    auth(x, epoch=False)
    x.add_argument("--lease-min", type=float, default=120)
    x = task.add_parser("takeover")
    x.add_argument("id")
    auth(x, epoch=False)
    x.add_argument("--reason", required=True)
    x = task.add_parser("consent-scope")
    x.add_argument("id")
    x.add_argument("--peer", required=True)
    x.add_argument("--own-scope", action="append", required=True)
    x.add_argument("--peer-scope", action="append", required=True)
    auth(x)
    for action in ("update", "state", "heartbeat", "release"):
        x = task.add_parser(action)
        x.add_argument("id")
        auth(x)
        if action in ("update", "state"):
            x.add_argument("--rev", type=int, required=True)
        if action == "update":
            x.add_argument("--set-json", required=True)
        if action == "state":
            x.add_argument("--to", required=True)
            x.add_argument("--note", default="")
        if action == "release":
            x.add_argument("--handoff-id")
    for action in ("snapshot", "verify", "postflight", "context", "handoff", "resume"):
        x = roots.add_parser(action)
        x.add_argument("id")
        if action in ("snapshot", "handoff"):
            auth(x)
        elif action in ("verify", "postflight"):
            x.add_argument("--agent", default="reader")
        elif action == "context":
            x.add_argument("--level", default="L1", choices=["L0", "L1", "L2", "L3"])
    rr = group("resource")
    for action in ("register", "search", "check", "move", "archive", "labels"):
        x = rr.add_parser(action)
        if action in ("register", "move", "archive", "labels"):
            auth(x, epoch=False)
        if action == "register":
            for flag in ("path", "name", "category", "type"):
                x.add_argument("--" + flag, required=True)
            for flag in ("labels", "description"):
                x.add_argument("--" + flag, default="")
        if action == "search":
            for flag in ("all", "any", "text", "category", "task"):
                x.add_argument("--" + flag, default="")
            x.add_argument("--include-archived", action="store_true")
        if action in ("move", "archive", "labels"):
            x.add_argument("rid")
        if action == "move":
            x.add_argument("new_path")
        if action == "archive":
            x.add_argument("--reason", required=True)
        if action == "labels":
            x.add_argument("--add", default="")
            x.add_argument("--remove", default="")
    e = group("evidence")
    for action in ("run", "list", "attach"):
        x = e.add_parser(action)
        x.add_argument("id")
        if action == "run":
            auth(x)
            x.add_argument("--cmd", dest="command", required=True)
        if action == "attach":
            auth(x, epoch=False)
            x.add_argument("--epoch", type=int)
            x.add_argument("--path", action="append", required=True)
            for flag in ("criteria", "level", "status", "attestation"):
                x.add_argument("--" + flag, required=True)
            for flag in ("note", "review-scope", "review-basis"):
                x.add_argument("--" + flag, default="")
    return p


def execute(a):
    if a.cmd == "db" and a.mode == "init":
        if a.client_version != CLIENT:
            raise HarnessError("unsupported writer version")
        return {"path": str(Store.init(a.state_dir).file)}
    db = Store(a.state_dir, client=a.client_version)
    if a.cmd == "db":
        if a.mode == "reconcile":
            with db.tx(True) as c:
                return {"interrupted": db.recover_runs(c)}
        if a.mode == "check":
            with db.tx() as c:
                return dict(integrity=c.execute("PRAGMA integrity_check").fetchone()[0],
                            foreign_keys=c.execute("PRAGMA foreign_key_check").fetchall())
        if a.mode == "restore":
            # Writer 버전 확인 뒤 별도의 복구 DB를 구축한다.
            with db.tx(True):
                pass
        result = db.backup(a.target)
        if a.mode == "restore":
            result.rotate_generation()
        return {"path": str(result.file)}
    if a.cmd == "legacy":
        if a.mode == "import":
            return import_json(db, a.source)
        return {"path": str(archived_file(db, a.path))}
    if a.cmd == "agent":
        if a.mode == "register":
            return db.register(a.id, dict(name=a.name, provider=a.provider, client=a.client))
        db.end(a.agent, a.session)
        return {"ended": a.session}
    if a.cmd == "task" and a.mode in ("list", "show"):
        with db.tx() as c:
            if a.mode == "list":
                return [json.loads(row[0]) for row in c.execute("SELECT payload FROM tasks ORDER BY id")]
            t = db.task(c, a.id)
            if a.events:
                return dict(task=t, events=[json.loads(r[0]) for r in c.execute(
                    "SELECT payload FROM events WHERE task=? ORDER BY seq", (a.id,))])
            return t
    if a.cmd == "evidence" and a.mode == "list":
        with db.tx() as c:
            db.task(c, a.id)
            return [json.loads(row[0]) for row in c.execute(
                "SELECT payload FROM evidence WHERE task=? ORDER BY seq", (a.id,))]
    if not a.repo:
        raise HarnessError("--repo required for this operation")
    repo = isolated(a.repo)
    separate(db.root, repo)
    if a.cmd == "identity":
        key = dump([str(repo), a.client, os.getenv("HARNESS_INSTANCE", "")])
        with db.tx(True) as c:
            if not c.execute("SELECT 1 FROM agents WHERE id=?", (a.agent_id,)).fetchone():
                raise HarnessError("unknown agent")
            c.execute("INSERT INTO bindings VALUES(?,?)", (key, dump(dict(
                agent_id=a.agent_id, worktree=str(repo), client=a.client, instance=os.getenv("HARNESS_INSTANCE", "")))))
        return {"agent_id": a.agent_id}
    if a.cmd == "start":
        env = safe_env()
        actor = a.agent or env.get("HARNESS_AGENT_ID")
        if not actor:
            key = dump([str(repo), detect_client(env), env.get("HARNESS_INSTANCE", "")])
            with db.tx() as c:
                row = c.execute("SELECT payload FROM bindings WHERE id=?", (key,)).fetchone()
            if not row:
                raise HarnessError("UNIDENTIFIED")
            actor = json.loads(row[0])["agent_id"]
        return db.start(actor, external=external_session_key(env), force=a.force_new_session, fields={"worktree": str(repo)})
    app = Candidate(db, repo)
    if a.cmd == "resource":
        def csv(value):
            return [x for x in value.split(",") if x]
        if a.mode == "search":
            return app.resource("search", csv(a.all), csv(a.any), a.text, a.category,
                                a.task, include_archived=a.include_archived)
        if a.mode == "check":
            return app.resource("check")
        auth = {"actor": a.agent, "session": a.session}
        if a.mode == "register":
            return app.resource("register", a.path, a.name, a.category, a.type, csv(a.labels), a.description, **auth)
        if a.mode == "move":
            return app.resource("move", a.rid, a.new_path, **auth)
        if a.mode == "archive":
            return app.resource("archive", a.rid, a.reason, **auth)
        return app.resource("set_labels", a.rid, csv(a.add), csv(a.remove), **auth)
    if a.cmd == "task":
        if a.mode == "create":
            return app.create(json.loads(Path(a.spec).read_text()), a.agent, a.session, lease_minutes=a.lease_min)
        if a.mode == "takeover":
            return app.takeover(a.id, a.agent, a.session, a.reason)
        if a.mode == "consent-scope":
            return app.consent(a.id, a.peer, a.agent, a.session, a.epoch, a.own_scope, a.peer_scope)
        if a.mode == "update":
            return app.edit(a.id, a.agent, a.session, a.epoch, a.rev, json.loads(a.set_json))
        if a.mode == "state":
            return app.transition(a.id, a.agent, a.session, a.epoch, a.rev, a.to, a.note)
        return app.lease(a.id, a.agent, a.session, a.epoch, release=a.mode == "release",
                         handoff_id=getattr(a, "handoff_id", None))
    if a.cmd == "evidence":
        if a.mode == "attach":
            return app.attach(a.id, a.agent, a.session, a.epoch, a.path, a.criteria.split(","),
                              a.level, a.status, a.attestation, a.note, a.review_scope, a.review_basis)
        return app.run(a.id, a.agent, a.session, a.epoch, a.command)
    if a.cmd == "snapshot":
        return app.snapshot(a.id, a.agent, a.session, a.epoch)
    if a.cmd == "context":
        return app.context(a.id, a.level)
    if a.cmd in ("verify", "postflight"):
        return app.review_view(a.id, a.agent)[3 if a.cmd == "verify" else 4]
    if a.cmd == "handoff":
        return app.handoff(a.id, a.agent, a.session, a.epoch)
    if a.cmd == "resume":
        return app.resume(a.id)
    raise HarnessError("unsupported command")


def main():
    args = parser().parse_args()
    try:
        result = execute(args)
    except (HarnessError, sqlite3.Error, OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if args.cmd == "evidence" and args.mode == "run" and result["status"] != "PASS":
        return 2
    if args.cmd == "verify" and result["overall"] != "VERIFIED":
        return 2
    if args.cmd == "resource" and args.mode == "check" and any(row["state"] != "OK" for row in result):
        return 2
    if args.cmd == "postflight" and result["status"] == "BLOCKED":
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
