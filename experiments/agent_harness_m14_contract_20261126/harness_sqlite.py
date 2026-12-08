#!/usr/bin/env python3
"""기존 CLI 명령의 격리 후보. 운영 하네스의 기본 경로를 사용하지 않는다."""
import argparse
import json
import os
import sqlite3
import sys
import subprocess
from pathlib import Path

BASE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(BASE / "scripts/agent_harness"))

from hlib.identity import detect_client, external_session_key, safe_env
from hlib.state import HarnessError

from candidate import Candidate
from migration import archived_artifact, archived_file, import_json
from compat import agent_profile, auth_args, identity
from store import CLIENT, Store, dump, isolated, separate, now_iso


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--state-dir", default=os.getenv("HARNESS_SQLITE_STATE"))
    p.add_argument("--repo", default=".")
    p.add_argument("--json", action="store_true")
    p.add_argument("--client-version", default=CLIENT)
    roots = p.add_subparsers(dest="cmd", required=True)

    def group(name):
        return roots.add_parser(name).add_subparsers(dest="mode", required=True)

    def auth(q, *, epoch=True):
        q.add_argument("--agent", required=True)
        q.add_argument("--session")
        if epoch:
            q.add_argument("--epoch", type=int)

    roots.add_parser("skills").add_argument("skill_id", nargs="?")
    db = group("db")
    db.add_parser("init")
    db.add_parser("check")
    db.add_parser("reconcile")
    db.add_parser("backup").add_argument("--target", required=True)
    db.add_parser("restore").add_argument("--target", required=True)
    legacy = group("legacy")
    imp = legacy.add_parser("import")
    imp.add_argument("--source", required=True)
    imp.add_argument("--external-manifest")
    art = legacy.add_parser("artifact")
    art.add_argument("evidence_id")
    art.add_argument("ordinal", type=int)
    legacy.add_parser("file").add_argument("path")
    agent = group("agent")
    x = agent.add_parser("register")
    x.add_argument("id")
    for field in ("name", "provider", "client"):
        x.add_argument("--" + field, required=True)
    for field in ("model", "effort", "worktree", "branch", "notes", "scopes", "permissions"):
        x.add_argument("--" + field, default="")
    for action in ("list", "show", "update", "status", "heartbeat", "session-start", "session-end"):
        x = agent.add_parser(action)
        if action in ("heartbeat", "session-end"):
            x.add_argument("session_id", nargs="?")
            x.add_argument("--session")
            x.add_argument("--agent")
            x.add_argument("--task")
            x.add_argument("--reason", default="")
            x.add_argument("--status", default="AVAILABLE")
        elif action != "list":
            x.add_argument("id")
            if action in ("update", "status"):
                x.add_argument("--session")
            if action == "update":
                x.add_argument("--set-json", required=True)
            if action == "status":
                x.add_argument("status", nargs="?")
                x.add_argument("--status", dest="status_opt")
                x.add_argument("--reason", default="")
                x.add_argument("--usage-remaining")
            if action == "session-start":
                x.add_argument("--model")
                x.add_argument("--effort")
    identity = group("identity")
    x = identity.add_parser("bind")
    x.add_argument("--agent-id", required=True)
    x.add_argument("--client")
    x.add_argument("--instance")
    identity.add_parser("show")
    identity.add_parser("unbind").add_argument("--agent-id", required=True)
    x = roots.add_parser("start")
    x.add_argument("--agent")
    x.add_argument("--force-new-session", action="store_true")
    x.add_argument("--hook", choices=["claude"], default=None)
    task = group("task")
    task.add_parser("list")
    x = task.add_parser("show")
    x.add_argument("id")
    x.add_argument("--events", action="store_true")
    x = task.add_parser("create")
    x.add_argument("--spec", required=True)
    auth(x, epoch=False)
    x.add_argument("--lease-min", type=float, default=120)
    x.add_argument("--allow-shared-scope", action="store_true")
    x = task.add_parser("takeover")
    x.add_argument("id")
    auth(x, epoch=False)
    x.add_argument("--reason", required=True)
    x.add_argument("--role", choices=["implementer", "reviewer"])
    x.add_argument("--user-approval-note", default="")
    x.add_argument("--rev", type=int)
    x.add_argument("--allow-shared-scope", action="store_true")
    x = task.add_parser("approve")
    x.add_argument("id")
    auth(x)
    x.add_argument("--action", required=True)
    x.add_argument("--user-quote", required=True)
    x = task.add_parser("adopt-worktree")
    x.add_argument("id")
    auth(x, epoch=False)
    x.add_argument("--rev", type=int, required=True)
    x.add_argument("--expected-worktree-json", required=True)
    x.add_argument("--expected-owner-json", required=True)
    x.add_argument("--approval", required=True)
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
            x.add_argument("--note", default="")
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
            x.add_argument("--agent", default="harness")
            x.add_argument("--keywords", default="")
            x.add_argument("--ref", default="origin/main")
            x.add_argument("--budget", type=int)
            x.add_argument("--metrics-only", action="store_true")
    rr = group("resource")
    for action in ("register", "search", "check", "move", "archive", "labels"):
        x = rr.add_parser(action)
        if action in ("register", "move", "archive", "labels"):
            x.add_argument("--agent")
            x.add_argument("--session")
        if action == "register":
            x.add_argument("legacy_path", nargs="?")
            x.add_argument("--path")
            for flag in ("name", "category", "type"):
                x.add_argument("--" + flag, required=True)
            for flag in ("labels", "description", "tasks", "agents"):
                x.add_argument("--" + flag, default="")
            for flag, default in (("status", "ACTIVE"), ("verification", "UNKNOWN"),
                                  ("backup", "UNKNOWN"), ("storage", "local")):
                x.add_argument("--" + flag, default=default)
        if action == "search":
            x.add_argument("--agent", default="")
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
            x.add_argument("--path", action="append", default=[])
            for flag in ("criteria", "level", "status"):
                x.add_argument("--" + flag, required=True)
            x.add_argument("--attestation", default="agent_claim")
            for flag in ("note", "review-scope", "review-basis"):
                x.add_argument("--" + flag, default="")
    return p


def execute(a):
    if a.cmd == "skills":
        skills = json.loads((BASE / "scripts/agent_harness/skills.json").read_text())["skills"]
        if a.skill_id:
            return next((row for row in skills if row["id"] == a.skill_id), {"error": "unknown skill"})
        return [{k: row[k] for k in ("id", "title", "env", "status")} for row in skills]
    if not a.state_dir:
        raise HarnessError("explicit isolated --state-dir or HARNESS_SQLITE_STATE required")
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
            return db.check()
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
            return import_json(db, a.source, a.external_manifest)
        if a.mode == "artifact":
            return archived_artifact(db, a.evidence_id, a.ordinal)
        return {"path": str(archived_file(db, a.path))}
    if a.cmd == "agent":
        if a.mode == "register":
            fields = {key: getattr(a, key) for key in
                      ("name", "provider", "client", "model", "effort", "worktree", "branch", "notes")}
            for key in ("scopes", "permissions"):
                fields[key] = [x for x in getattr(a, key).split(",") if x]
            return db.register(a.id, fields)
        if a.mode == "session-start":
            fields = {key: getattr(a, key) for key in ("model", "effort") if getattr(a, key)}
            return db.start(a.id, fields=fields)
        if a.mode in ("session-end", "heartbeat"):
            sid = a.session_id or a.session
            with db.tx(True) as c:
                row = c.execute("SELECT agent FROM sessions WHERE id=?", (sid,)).fetchone()
                if not row:
                    raise HarnessError("unknown session")
                actor = a.agent or row[0]
                rec = db.session(c, actor, sid)
                if a.mode == "session-end":
                    rec.update(ended_at=now_iso(), end_reason=a.reason)
                else:
                    rec.update(last_heartbeat=now_iso(), current_task=a.task)
                c.execute("UPDATE sessions SET ended=?,payload=? WHERE id=?",
                          (int(a.mode == "session-end"), dump(rec), sid))
            return {"ended": sid} if a.mode == "session-end" else {"ok": True}
        return agent_profile(db, a)
    if a.cmd == "task" and a.mode in ("list", "show"):
        with db.tx() as c:
            if a.mode == "list":
                return [{**task, "lease_active": db.active(task),
                         "verification": (task.get("last_verification") or {}).get("overall")}
                        for (raw,) in c.execute("SELECT payload FROM tasks ORDER BY id")
                        for task in (json.loads(raw),)]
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
        return identity(db, repo, a)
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
        session = db.start(actor, external=external_session_key(env), force=a.force_new_session,
                           fields={"worktree": str(repo)})
        return dict(session, status="OK", text=f"Harness session {session['session_id']}")
    app = Candidate(db, repo)
    if a.cmd == "resource" and a.mode not in ("check", "search") and not a.agent:
        a.agent = safe_env().get("HARNESS_AGENT_ID")
        if not a.agent:
            raise HarnessError("resource mutation needs --agent or HARNESS_AGENT_ID")
    if a.cmd in ("task", "evidence", "snapshot", "handoff") or (
            a.cmd == "resource" and a.mode not in ("check", "search")):
        auth_args(db, a)
    if a.cmd == "resource":
        def csv(value):
            return [x for x in value.split(",") if x]
        if a.mode == "search":
            return app.resource("search", csv(a.all), csv(a.any), a.text, a.category,
                                a.task, a.agent, include_archived=a.include_archived)
        if a.mode == "check":
            return app.resource("check")
        auth = {"actor": a.agent, "session": a.session}
        if a.mode == "register":
            path = a.path or a.legacy_path
            if not path or (a.path and a.legacy_path and a.path != a.legacy_path):
                raise HarnessError("one resource path is required")
            return app.resource("register", path, a.name, a.category, a.type, csv(a.labels), a.description,
                                csv(a.tasks), csv(a.agents), a.status, a.verification, None,
                                a.backup, a.storage, **auth)
        if a.mode == "move":
            return app.resource("move", a.rid, a.new_path, **auth)
        if a.mode == "archive":
            return app.resource("archive", a.rid, a.reason, **auth)
        return app.resource("set_labels", a.rid, csv(a.add), csv(a.remove), **auth)
    if a.cmd == "task":
        if getattr(a, "allow_shared_scope", False):
            raise HarnessError("requires bilateral scope consent")
        if a.mode == "approve":
            with db.tx(True) as c:
                task = db.task(c, a.id)
                app.worktree(task)
                db.authority(c, task, a.agent, a.session, a.epoch)
                if not a.user_quote.strip() or not a.action.strip():
                    raise HarnessError("action and approval note required")
                db.event(c, a.id, a.agent, "approval_note", dict(action=a.action, user_quote=a.user_quote,
                                                               advisory_only=True))
            return {"recorded": True, "advisory_only": True}
        if a.mode == "create":
            return app.create(json.loads(Path(a.spec).read_text()), a.agent, a.session, lease_minutes=a.lease_min)
        if a.mode == "takeover":
            if a.role == "reviewer":
                raise HarnessError("use reviewer designation without ownership takeover")
            return app.takeover(a.id, a.agent, a.session, a.reason,
                                approval=a.user_approval_note, revision=a.rev)
        if a.mode == "adopt-worktree":
            return app.adopt_worktree(a.id, a.agent, a.session, a.rev,
                                      json.loads(a.expected_worktree_json), json.loads(a.expected_owner_json), a.approval)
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
        with app.view(app.view_data(a.id)) as view:
            from hlib.context import build
            result = build(view, repo, a.id, a.level, keywords=a.keywords.split(",") if a.keywords else None,
                           ref=a.ref, budget_bytes=a.budget, persist=False)
        return result["metrics"] if a.metrics_only else result
    if a.cmd in ("verify", "postflight"):
        return app.review_view(a.id, a.agent)[3 if a.cmd == "verify" else 4]
    if a.cmd == "handoff":
        return app.handoff(a.id, a.agent, a.session, a.epoch)
    if a.cmd == "resume":
        return app.resume(a.id)
    raise HarnessError("unsupported command")


def main():
    argv = sys.argv[1:]
    prefix = argparse.ArgumentParser(add_help=False)
    prefix.add_argument("--repo")
    prefix.add_argument("--state-dir")
    prefix.add_argument("--json", action="store_true")
    prefix.add_argument("--client-version")
    prefix.add_argument("tail", nargs=argparse.REMAINDER)
    options, unparsed = prefix.parse_known_args(argv)
    if not unparsed and options.tail[:1] == ["preflight"]:
        import preflight as m0
        rest = options.tail[1:]
        if "--help" not in rest and "-h" not in rest:
            if options.repo and "--repo" not in rest:
                rest += ["--repo", options.repo]
            if options.json and "--json" not in rest:
                rest += ["--json"]
            parsed = m0.build_arg_parser().parse_args(rest)
            try:
                repo = isolated(parsed.repo)
                common = subprocess.check_output(
                    ["git", "-C", str(repo), "rev-parse", "--path-format=absolute", "--git-common-dir"],
                    text=True).strip()
                isolated(common)
                if parsed.json_out:
                    isolated(parsed.json_out)
            except (HarnessError, subprocess.SubprocessError) as exc:
                print(f"ERROR: {exc}", file=sys.stderr)
                return 2
        return m0.main(rest)
    args = parser().parse_args(argv)
    try:
        result = execute(args)
    except (HarnessError, sqlite3.Error, OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    if args.cmd == "start" and args.hook == "claude":
        result = {"hookSpecificOutput": {"hookEventName": "SessionStart", "additionalContext": result["text"]}}
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if args.cmd == "db" and args.mode == "check" and not result["ok"]:
        return 2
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
