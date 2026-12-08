"""기존 호출 형식의 변환. 생략된 권한은 현재 다른 창의 세션에서 빌리지 않는다."""
import json
import os

from hlib.agents import STATUSES, AgentRegistry
from hlib.common import now_iso
from hlib.identity import detect_client, safe_env
from hlib.state import HarnessError

from store import boot, dump, payload


def bind_key(repo, client, instance):
    return dump([str(repo), client, instance])


def identity(db, repo, args):
    env = safe_env()
    client = getattr(args, "client", None) or detect_client(env)
    instance = getattr(args, "instance", None)
    if instance is None:
        instance = env.get("HARNESS_INSTANCE", "")
    key = bind_key(repo, client, instance)
    with db.tx(args.mode != "show") as c:
        if args.mode == "bind":
            if not c.execute("SELECT 1 FROM agents WHERE id=?", (args.agent_id,)).fetchone():
                raise HarnessError("unknown agent")
            old = payload(c.execute("SELECT payload FROM bindings WHERE id=?", (key,)).fetchone())
            if old and old["agent_id"] != args.agent_id:
                raise HarnessError("binding already assigned")
            rec = dict(agent_id=args.agent_id, worktree=str(repo), client=client, instance=instance)
            c.execute("INSERT OR IGNORE INTO bindings VALUES(?,?)", (key, dump(rec)))
            return rec
        bindings = [(k, json.loads(raw)) for k, raw in c.execute("SELECT id,payload FROM bindings ORDER BY id")]
        if args.mode == "unbind":
            ids = [k for k, row in bindings if row["worktree"] == str(repo) and row["agent_id"] == args.agent_id]
            c.executemany("DELETE FROM bindings WHERE id=?", [(k,) for k in ids])
            return {"removed": len(ids)}
        bound = dict(bindings).get(key, {}).get("agent_id")
        explicit = env.get("HARNESS_AGENT_ID")
        actor = explicit or bound
        return dict(resolved=dict(agent_id=actor, status="IDENTIFIED" if actor else "UNIDENTIFIED",
                                  source="env" if explicit else "binding:worktree+client" if bound else None),
                    bindings=[rec for _, rec in bindings])


def agent_profile(db, args):
    write = args.mode in ("update", "status")
    with db.tx(write) as c:
        if args.mode == "list":
            return [project_profile(c, json.loads(row[0])) for row in c.execute("SELECT payload FROM agents ORDER BY id")]
        rec = payload(c.execute("SELECT payload FROM agents WHERE id=?", (args.id,)).fetchone())
        if rec is None:
            raise HarnessError("unknown agent")
        if args.mode == "show":
            return {"agent": project_profile(c, rec), "events": []}
        db.session(c, args.id, args.session or os.getenv("HARNESS_SESSION_ID"))
        if args.mode == "update":
            changes = json.loads(args.set_json)
            if set(changes) - {"model", "effort", "worktree", "branch", "scopes", "permissions", "notes", "name"}:
                raise HarnessError("unsupported agent profile fields")
        else:
            status = args.status_opt or args.status
            if not status or status not in STATUSES or (args.status and args.status_opt and args.status != args.status_opt):
                raise HarnessError("invalid agent status")
            changes = dict(manual_status=status, status_reason=args.reason, status_source="manual")
            if args.usage_remaining is not None:
                changes["usage"] = dict(remaining=args.usage_remaining, source="manual", recorded_at=now_iso())
        AgentRegistry._no_secrets(changes)
        rec.update(changes, revision=rec.get("revision", 0) + 1)
        c.execute("UPDATE agents SET payload=? WHERE id=?", (dump(rec), args.id))
        return project_profile(c, rec)


def project_profile(c, rec):
    sid = c.execute("SELECT id,payload FROM sessions WHERE agent=? AND boot=? AND ended=0",
                    (rec["agent_id"], boot())).fetchone()
    rec["current_session"] = sid[0] if sid else None
    if sid:
        session = json.loads(sid[1])
        rec.update(last_activity=session.get("last_heartbeat"), current_task=session.get("current_task"))
    rec["detected_status"] = "RUNNING" if sid else "OFFLINE"
    return rec


def auth_args(db, args):
    if not getattr(args, "agent", None):
        return
    args.session = getattr(args, "session", None) or os.getenv("HARNESS_SESSION_ID")
    if not args.session:
        raise HarnessError("provide --session or HARNESS_SESSION_ID from this client's start")
    if hasattr(args, "epoch") and args.epoch is None and not (
            args.cmd == "evidence" and getattr(args, "attestation", "") == "independent_review"):
        raise HarnessError("explicit --epoch required; use the epoch returned by takeover")
    if args.cmd == "task" and args.mode == "release" and args.handoff_id is None:
        with db.tx() as c:
            task = db.task(c, args.id)
            db.authority(c, task, args.agent, args.session, args.epoch)
            args.handoff_id = task.get("handoff_id")
