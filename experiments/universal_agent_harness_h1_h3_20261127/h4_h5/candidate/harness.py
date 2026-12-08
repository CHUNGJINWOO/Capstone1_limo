#!/usr/bin/env python3
"""Agent Development Harness M1 CLI (표준 라이브러리만 사용). M0 preflight를 그대로 재사용하고 그 위에 작업 관리·증거·인계를 더한다.

모든 에이전트(Claude Code, Codex, Gemini, Antigravity …)가 공통으로 쓸 수 있는 유일한 접점은 "셸 명령 실행 + JSON 출력"이라고
보고, 핵심 로직은 이 CLI 하나에 두었다. 에이전트별 Hook·Skill 연동은 이 CLI를 부르는 얇은 어댑터로 따로 만든다(설계 문서 §5).

  harness.py preflight ...                       -> M0 preflight (unchanged; arguments passed through)
  harness.py task create --spec t.json --agent A  | show ID | list | update | state | heartbeat | release | takeover | approve
  harness.py snapshot ID --agent A                -> start snapshot of pre-existing dirty files
  harness.py evidence run ID --agent A --cmd C    -> run a command declared in task.test_commands, record exit code + log
  harness.py evidence attach ID --agent A ...     -> attach an artifact / claim (agent_claim never verifies)
  harness.py verify ID --agent A                  -> per-criterion verdicts
  harness.py postflight ID --agent A              -> preserved pre-existing work, out-of-scope changes, secret scan
  harness.py context ID [--level L0|L1|L2]        -> task-focused context bundle + metrics
  harness.py handoff ID --agent A                 -> handoff.md (+ doc update proposals)
  harness.py skills [ID]                          -> skill registry (skills.json)
Exit codes: 0 ok, 2 blocked/not verified/conflict, 3 usage error.
State dir default: <git-common-dir>/agent_harness (shared by all worktrees, not committed).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
# wheel에서는 패키지 내부 이름을, 소스 직접 실행에서는 기존 모듈명을 사용한다.
if __package__:
    from .hlib import context as ctxmod  # noqa: E402
    from .hlib.common import default_state_dir  # noqa: E402
    from .hlib.evidence import Evidence, verify  # noqa: E402
    from .hlib.handoff import generate  # noqa: E402
    from .hlib.postflight import postflight, take_snapshot  # noqa: E402
    from .hlib.state import HarnessError, OwnershipError, Registry, RevisionConflict, ScopeConflict  # noqa: E402
    from .hlib.startup import start
    from .hlib.identity import IdentityStore, detect_client, resolve, safe_env
    from .hlib.agents import AgentRegistry
    from .hlib.resources import ResourceRegistry
    from . import preflight as m0
else:
    from hlib import context as ctxmod  # noqa: E402
    from hlib.common import default_state_dir  # noqa: E402
    from hlib.evidence import Evidence, verify  # noqa: E402
    from hlib.handoff import generate  # noqa: E402
    from hlib.postflight import postflight, take_snapshot  # noqa: E402
    from hlib.state import HarnessError, OwnershipError, Registry, RevisionConflict, ScopeConflict  # noqa: E402
    from hlib.startup import start
    from hlib.identity import IdentityStore, detect_client, resolve, safe_env
    from hlib.agents import AgentRegistry
    from hlib.resources import ResourceRegistry
    import preflight as m0


def _out(obj, as_json: bool):
    if as_json:
        print(json.dumps(obj, indent=1, ensure_ascii=False))
    elif isinstance(obj, dict) and "text" in obj:
        print(obj["text"])
    else:
        print(json.dumps(obj, indent=1, ensure_ascii=False))


def _preflight(rest):
    """M0 preflight 재사용. --task-id가 레지스트리 작업이면 그 작업의 base_commit을 기본값으로 넣는다
    (scopes.json의 고정 baseline_commit이 오래돼 매번 HEAD_BASE_MISMATCH 경고가 나던 M0-D2 대응)."""
    rest = list(rest)
    if "--task-id" in rest and "--base-commit" not in rest:
        tid = rest[rest.index("--task-id") + 1]
        repo = Path(rest[rest.index("--repo") + 1]).resolve() if "--repo" in rest else Path(".").resolve()
        sd = rest[rest.index("--state-dir") + 1] if "--state-dir" in rest else None
        if sd:
            i = rest.index("--state-dir"); del rest[i:i + 2]
        try:
            t = Registry(Path(sd) if sd else default_state_dir(repo)).load(tid)
            if t.get("base_commit"):
                rest += ["--base-commit", str(t["base_commit"]).split()[0]]
        except HarnessError:
            pass
    elif "--state-dir" in rest:
        i = rest.index("--state-dir"); del rest[i:i + 2]
    return m0.main(rest)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="harness", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--repo", default=".")
    p.add_argument("--state-dir", default=None)
    p.add_argument("--json", action="store_true")
    sp = p.add_subparsers(dest="command", required=True)

    sp.add_parser("preflight", add_help=False)

    t = sp.add_parser("task")
    tsp = t.add_subparsers(dest="tcmd", required=True)
    c = tsp.add_parser("create"); c.add_argument("--spec", required=True); c.add_argument("--agent", required=True)
    c.add_argument("--allow-shared-scope", action="store_true"); c.add_argument("--lease-min", type=int, default=120)
    c.add_argument("--session", default=None)
    s = tsp.add_parser("show"); s.add_argument("id"); s.add_argument("--events", action="store_true")
    tsp.add_parser("list")
    u = tsp.add_parser("update"); u.add_argument("id"); u.add_argument("--agent", required=True)
    u.add_argument("--rev", type=int, required=True); u.add_argument("--set-json", required=True); u.add_argument("--note", default="")
    u.add_argument("--session", default=None); u.add_argument("--epoch", type=int, default=None)
    st = tsp.add_parser("state"); st.add_argument("id"); st.add_argument("--agent", required=True)
    st.add_argument("--rev", type=int, required=True); st.add_argument("--to", required=True); st.add_argument("--note", default="")
    st.add_argument("--session", default=None); st.add_argument("--epoch", type=int, default=None)
    for name in ("heartbeat", "release"):
        x = tsp.add_parser(name); x.add_argument("id"); x.add_argument("--agent", required=True)
        x.add_argument("--session", default=None); x.add_argument("--epoch", type=int, default=None)
    tk = tsp.add_parser("takeover"); tk.add_argument("id"); tk.add_argument("--agent", required=True)
    tk.add_argument("--reason", required=True); tk.add_argument("--user-approval-note", default="")
    tk.add_argument("--session", default=None); tk.add_argument("--allow-shared-scope", action="store_true")
    tk.add_argument("--role", default=None, choices=["implementer", "reviewer"])
    ap = tsp.add_parser("approve"); ap.add_argument("id"); ap.add_argument("--agent", required=True)
    ap.add_argument("--action", required=True); ap.add_argument("--user-quote", required=True)

    sn = sp.add_parser("snapshot"); sn.add_argument("id"); sn.add_argument("--agent", required=True)

    e = sp.add_parser("evidence")
    esp = e.add_subparsers(dest="ecmd", required=True)
    er = esp.add_parser("run"); er.add_argument("id"); er.add_argument("--agent", required=True); er.add_argument("--cmd", dest="command_id", required=True)
    er.add_argument("--session", default=None)
    ea = esp.add_parser("attach"); ea.add_argument("id"); ea.add_argument("--agent", required=True)
    ea.add_argument("--path", action="append", default=[]); ea.add_argument("--criteria", required=True)
    ea.add_argument("--level", required=True); ea.add_argument("--status", required=True)
    ea.add_argument("--attestation", default="agent_claim"); ea.add_argument("--note", default="")
    ea.add_argument("--session", default=None); ea.add_argument("--review-scope", default=""); ea.add_argument("--review-basis", default="")
    el = esp.add_parser("list"); el.add_argument("id")

    v = sp.add_parser("verify"); v.add_argument("id"); v.add_argument("--agent", required=True)
    pf = sp.add_parser("postflight"); pf.add_argument("id"); pf.add_argument("--agent", required=True)
    cx = sp.add_parser("context"); cx.add_argument("id"); cx.add_argument("--level", default="L1", choices=["L0", "L1", "L2", "L3"])
    cx.add_argument("--keywords", default=""); cx.add_argument("--ref", default="origin/main")
    cx.add_argument("--budget", type=int, default=None); cx.add_argument("--agent", default="harness")
    cx.add_argument("--metrics-only", action="store_true")
    h = sp.add_parser("handoff"); h.add_argument("id"); h.add_argument("--agent", required=True)
    rs = sp.add_parser("resume"); rs.add_argument("id")
    st_ = sp.add_parser("start"); st_.add_argument("--force-new-session", action="store_true"); st_.add_argument("--hook", default="")
    idp = sp.add_parser("identity"); isp = idp.add_subparsers(dest="icmd", required=True)
    b = isp.add_parser("bind"); b.add_argument("--agent-id", required=True); b.add_argument("--client", default=None)
    b.add_argument("--instance", default="")
    isp.add_parser("show")
    b = isp.add_parser("unbind"); b.add_argument("--agent-id", required=True)
    sk = sp.add_parser("skills"); sk.add_argument("skill_id", nargs="?")

    ag = sp.add_parser("agent")
    asp = ag.add_subparsers(dest="acmd", required=True)
    a = asp.add_parser("register"); a.add_argument("agent_id")
    for f in ("--name", "--provider", "--client"):
        a.add_argument(f, required=True)
    for f in ("--model", "--effort", "--worktree", "--branch", "--notes"):
        a.add_argument(f, default="UNKNOWN" if f in ("--model", "--effort") else "")
    a.add_argument("--scopes", default=""); a.add_argument("--permissions", default="")
    asp.add_parser("list")
    a = asp.add_parser("show"); a.add_argument("agent_id")
    a = asp.add_parser("update"); a.add_argument("agent_id"); a.add_argument("--set-json", required=True)
    a = asp.add_parser("status"); a.add_argument("agent_id"); a.add_argument("--status", required=True)
    a.add_argument("--reason", default=""); a.add_argument("--usage-remaining", default=None)
    a = asp.add_parser("session-start"); a.add_argument("agent_id"); a.add_argument("--model", default=None); a.add_argument("--effort", default=None)
    a = asp.add_parser("session-end"); a.add_argument("session_id"); a.add_argument("--reason", required=True)
    a.add_argument("--status", default="AVAILABLE")
    a = asp.add_parser("heartbeat"); a.add_argument("session_id"); a.add_argument("--task", default=None)

    rs_ = sp.add_parser("resource")
    rsp = rs_.add_subparsers(dest="rcmd", required=True)
    a = rsp.add_parser("register"); a.add_argument("path")
    for f in ("--name", "--category", "--type"):
        a.add_argument(f, required=True)
    a.add_argument("--labels", default=""); a.add_argument("--description", default="")
    a.add_argument("--tasks", default=""); a.add_argument("--agents", default=""); a.add_argument("--status", default="ACTIVE")
    a.add_argument("--verification", default="UNKNOWN"); a.add_argument("--backup", default="UNKNOWN"); a.add_argument("--storage", default="local")
    a = rsp.add_parser("search"); a.add_argument("--all", default=""); a.add_argument("--any", default=""); a.add_argument("--text", default="")
    a.add_argument("--category", default=""); a.add_argument("--task", default=""); a.add_argument("--agent", default="")
    a.add_argument("--include-archived", action="store_true")
    rsp.add_parser("check")
    a = rsp.add_parser("move"); a.add_argument("rid"); a.add_argument("new_path")
    a = rsp.add_parser("archive"); a.add_argument("rid"); a.add_argument("--reason", required=True)
    a = rsp.add_parser("labels"); a.add_argument("rid"); a.add_argument("--add", default=""); a.add_argument("--remove", default="")
    return p


def main(argv=None, *, profile=None) -> int:
    # 프로파일 전달은 내부 호출 전용이며 기존 CLI 인자와 출력 계약을 유지한다.
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "preflight":
        return _preflight(argv[1:])
    args = build_parser().parse_args(argv)
    repo = Path(args.repo).resolve()
    reg = Registry(Path(args.state_dir) if args.state_dir else default_state_dir(repo), repo=repo)
    try:
        if args.command == "task":
            if args.tcmd == "create":
                spec = json.loads(Path(args.spec).read_text())
                _out(reg.create(spec, args.agent, args.lease_min, args.allow_shared_scope, session=args.session), True)
            elif args.tcmd == "show":
                t = reg.load(args.id)
                if args.events:
                    t = {"task": t, "events": reg.events(args.id)}
                _out(t, True)
            elif args.tcmd == "list":
                rows = [{k: t.get(k) for k in ("task_id", "state", "owner", "lease_expires_at", "revision", "handoff_status")}
                        | {"lease_active": reg.lease_active(t), "verification": (t.get("last_verification") or {}).get("overall")}
                        for t in reg.list()]
                _out(rows, True)
            elif args.tcmd == "update":
                _out(reg.update(args.id, args.agent, args.rev, json.loads(args.set_json), args.note,
                                session=args.session, epoch=args.epoch), True)
            elif args.tcmd == "state":
                _out(reg.transition(args.id, args.agent, args.rev, args.to, args.note,
                                    session=args.session, epoch=args.epoch, repo=repo), True)
            elif args.tcmd == "heartbeat":
                _out(reg.heartbeat(args.id, args.agent, session=args.session, epoch=args.epoch), True)
            elif args.tcmd == "release":
                _out(reg.release(args.id, args.agent, session=args.session, epoch=args.epoch), True)
            elif args.tcmd == "takeover":
                # M1.3 수정: 이전 세션 종료 여부는 CLI가 잠금 없이 사전 조회하지 않고 Registry.takeover 잠금 내부에서 판정한다.
                _out(reg.takeover(args.id, args.agent, args.reason, args.user_approval_note,
                                  session=args.session, allow_shared_scope=args.allow_shared_scope, role=args.role), True)
            elif args.tcmd == "approve":
                _out(reg.record_approval(args.id, args.agent, args.action, args.user_quote), True)
            return 0
        if args.command == "snapshot":
            _out(take_snapshot(reg, repo, args.id, args.agent), True)
            return 0
        if args.command == "evidence":
            ev = Evidence(reg, repo, profile=profile)
            if args.ecmd == "run":
                r = ev.run(args.id, args.agent, args.command_id, session=args.session)
                _out(r, True)
                return 0 if r["status"] == "PASS" else 2
            if args.ecmd == "attach":
                _out(ev.attach(args.id, args.agent, args.path, [c for c in args.criteria.split(",") if c],
                               args.level, args.status, args.attestation, args.note, session=args.session,
                               review_scope=args.review_scope, review_basis=args.review_basis), True)
                return 0
            _out(ev.records(args.id), True)
            return 0
        if args.command == "verify":
            r = verify(reg, repo, args.id, args.agent)
            _out(r, True)
            return 0 if r["overall"] == "VERIFIED" else 2
        if args.command == "postflight":
            r = postflight(reg, repo, args.id, args.agent)
            _out(r, True)
            return 2 if r["status"] == "BLOCKED" else 0
        if args.command == "context":
            kws = [k for k in args.keywords.split(",") if k.strip()]
            r = ctxmod.build(reg, repo, args.id, args.level, kws, args.ref, args.budget, agent=args.agent)
            _out(r["metrics"] if args.metrics_only else r, args.json or args.metrics_only)
            return 0
        if args.command == "handoff":
            # 프로파일별 문서 변경 제안 범위를 적용하고 기존 기본값은 그대로 둔다.
            paths = profile.data["handoff"]["source_prefixes"] if profile else None
            _out(generate(reg, repo, args.id, args.agent, source_prefixes=paths), True)
            return 0
        if args.command == "start":
            r = start(reg, repo, args.force_new_session)
            if args.hook == "claude" and r.get("status") == "OK":
                # Claude Code SessionStart hook 출력 형식: additionalContext로 첫 맥락에 넣는다.
                print(json.dumps({"hookSpecificOutput": {"hookEventName": "SessionStart", "additionalContext": r["text"]}}, ensure_ascii=False))
                return 0
            _out(r if r.get("status") != "OK" else {k: v for k, v in r.items() if k != "text"} | {"text": r["text"]}, True)
            return 0 if r.get("status") == "OK" else (2 if r.get("status") == "DUPLICATE_SESSION" else 3)
        if args.command == "identity":
            store = IdentityStore(reg.root)
            if args.icmd == "bind":
                AgentRegistry(reg.root).load(args.agent_id)  # 등록된 에이전트만 바인딩
                _out(store.bind(args.agent_id, args.client or detect_client(safe_env()), str(repo), args.instance), True)
            elif args.icmd == "show":
                _out({"resolved": resolve(reg.root, repo), "bindings": store.load()}, True)
            elif args.icmd == "unbind":
                _out({"removed": store.unbind(args.agent_id, str(repo))}, True)
            return 0
        if args.command == "agent":
            ar = AgentRegistry(reg.root)
            csv = lambda v: [x for x in v.split(",") if x]
            if args.acmd == "register":
                _out(ar.register(args.agent_id, args.name, args.provider, args.client, args.model, args.effort,
                                 args.worktree, args.branch, csv(args.scopes), csv(args.permissions), args.notes), True)
            elif args.acmd == "list":
                _out([{k: a.get(k) for k in ("agent_id", "name", "model", "effort", "manual_status", "detected_status",
                                             "current_session", "current_task", "last_activity")} for a in ar.list()], True)
            elif args.acmd == "show":
                _out({"agent": ar.with_detected(ar.load(args.agent_id)), "events": ar.events(args.agent_id)[-10:]}, True)
            elif args.acmd == "update":
                _out(ar.update_profile(args.agent_id, json.loads(args.set_json)), True)
            elif args.acmd == "status":
                _out(ar.set_status(args.agent_id, args.status, args.reason, usage_remaining=args.usage_remaining), True)
            elif args.acmd == "session-start":
                _out(ar.start_session(args.agent_id, args.model, args.effort), True)
            elif args.acmd == "session-end":
                ar.end_session(args.session_id, args.reason, args.status); _out({"ended": args.session_id}, True)
            elif args.acmd == "heartbeat":
                ar.heartbeat(args.session_id, args.task); _out({"ok": True}, True)
            return 0
        if args.command == "resource":
            rr = ResourceRegistry(reg.root, repo)
            csv = lambda v: [x for x in v.split(",") if x]
            if args.rcmd == "register":
                _out(rr.register(args.path, args.name, args.category, args.type, csv(args.labels), args.description,
                                 csv(args.tasks), csv(args.agents), args.status, args.verification, None, args.backup, args.storage), True)
            elif args.rcmd == "search":
                _out([{k: r[k] for k in ("resource_id", "name", "category", "path", "labels", "lifecycle", "verification")}
                      for r in rr.search(csv(args.all), csv(args.any), args.text, args.category, args.task, args.agent,
                                         args.include_archived)], True)
            elif args.rcmd == "check":
                rows = rr.check(); _out(rows, True)
                return 2 if any(r["state"] != "OK" for r in rows) else 0
            elif args.rcmd == "move":
                _out(rr.move(args.rid, args.new_path), True)
            elif args.rcmd == "archive":
                _out(rr.archive(args.rid, args.reason), True)
            elif args.rcmd == "labels":
                _out(rr.set_labels(args.rid, csv(args.add), csv(args.remove)), True)
            return 0
        if args.command == "resume":
            # 중단된 작업을 이어받는 에이전트가 가장 먼저 볼 요약: 소유·lease·최근 이벤트·handoff 위치·다음 단계.
            t = reg.load(args.id)
            ev = reg.events(args.id)
            hp = reg.task_dir(args.id) / "handoff.md"
            _out({"task_id": t["task_id"], "state": t["state"], "owner": t.get("owner"), "lease_active": reg.lease_active(t),
                  "lease_expires_at": t.get("lease_expires_at"), "lease_epoch": t.get("lease_epoch"),
                  "last_verification": t.get("last_verification"), "last_postflight": t.get("last_postflight"),
                  "handoff": str(hp) if hp.exists() else None, "next_steps": t.get("next_steps"),
                  "open_issues": t.get("open_issues"), "recent_events": ev[-8:],
                  "corrupt_event_lines": reg.last_corrupt_event_lines,
                  "how_to_continue": ["harness task takeover <id> --agent <you> --reason ... (after lease expiry or with user note)",
                                      "harness context <id> --level L1", "harness snapshot <id> --agent <you>"]}, True)
            return 0
        if args.command == "skills":
            reg_ = json.loads((HERE / "skills.json").read_text())
            if args.skill_id:
                _out(next((s for s in reg_["skills"] if s["id"] == args.skill_id), {"error": "unknown skill"}), True)
            else:
                _out([{k: s[k] for k in ("id", "title", "env", "status")} for s in reg_["skills"]], True)
            return 0
    except (RevisionConflict, ScopeConflict, OwnershipError) as e:
        print(f"CONFLICT: {type(e).__name__}: {e}", file=sys.stderr)
        return 2
    except (HarnessError, ValueError) as e:  # AgentError·ResourceError는 ValueError 하위
        print(f"ERROR: {e}", file=sys.stderr)
        return 3
    return 3


if __name__ == "__main__":
    sys.exit(main())
