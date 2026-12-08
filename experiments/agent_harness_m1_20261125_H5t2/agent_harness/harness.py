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
sys.path.insert(0, str(HERE))

from hlib import context as ctxmod  # noqa: E402
from hlib.common import default_state_dir  # noqa: E402
from hlib.evidence import Evidence, verify  # noqa: E402
from hlib.handoff import generate  # noqa: E402
from hlib.postflight import postflight, take_snapshot  # noqa: E402
from hlib.state import HarnessError, OwnershipError, Registry, RevisionConflict, ScopeConflict  # noqa: E402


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
    import preflight as m0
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
    s = tsp.add_parser("show"); s.add_argument("id"); s.add_argument("--events", action="store_true")
    tsp.add_parser("list")
    u = tsp.add_parser("update"); u.add_argument("id"); u.add_argument("--agent", required=True)
    u.add_argument("--rev", type=int, required=True); u.add_argument("--set-json", required=True); u.add_argument("--note", default="")
    st = tsp.add_parser("state"); st.add_argument("id"); st.add_argument("--agent", required=True)
    st.add_argument("--rev", type=int, required=True); st.add_argument("--to", required=True); st.add_argument("--note", default="")
    for name in ("heartbeat", "release"):
        x = tsp.add_parser(name); x.add_argument("id"); x.add_argument("--agent", required=True)
    tk = tsp.add_parser("takeover"); tk.add_argument("id"); tk.add_argument("--agent", required=True)
    tk.add_argument("--reason", required=True); tk.add_argument("--user-approval-note", default="")
    ap = tsp.add_parser("approve"); ap.add_argument("id"); ap.add_argument("--agent", required=True)
    ap.add_argument("--action", required=True); ap.add_argument("--user-quote", required=True)

    sn = sp.add_parser("snapshot"); sn.add_argument("id"); sn.add_argument("--agent", required=True)

    e = sp.add_parser("evidence")
    esp = e.add_subparsers(dest="ecmd", required=True)
    er = esp.add_parser("run"); er.add_argument("id"); er.add_argument("--agent", required=True); er.add_argument("--cmd", dest="command_id", required=True)
    ea = esp.add_parser("attach"); ea.add_argument("id"); ea.add_argument("--agent", required=True)
    ea.add_argument("--path", action="append", default=[]); ea.add_argument("--criteria", required=True)
    ea.add_argument("--level", required=True); ea.add_argument("--status", required=True)
    ea.add_argument("--attestation", default="agent_claim"); ea.add_argument("--note", default="")
    el = esp.add_parser("list"); el.add_argument("id")

    v = sp.add_parser("verify"); v.add_argument("id"); v.add_argument("--agent", required=True)
    pf = sp.add_parser("postflight"); pf.add_argument("id"); pf.add_argument("--agent", required=True)
    cx = sp.add_parser("context"); cx.add_argument("id"); cx.add_argument("--level", default="L1", choices=["L0", "L1", "L2", "L3"])
    cx.add_argument("--keywords", default=""); cx.add_argument("--ref", default="origin/main")
    cx.add_argument("--budget", type=int, default=None); cx.add_argument("--agent", default="harness")
    cx.add_argument("--metrics-only", action="store_true")
    h = sp.add_parser("handoff"); h.add_argument("id"); h.add_argument("--agent", required=True)
    rs = sp.add_parser("resume"); rs.add_argument("id")
    sk = sp.add_parser("skills"); sk.add_argument("skill_id", nargs="?")
    return p


def main(argv=None) -> int:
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
                _out(reg.create(spec, args.agent, args.lease_min, args.allow_shared_scope), True)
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
                _out(reg.update(args.id, args.agent, args.rev, json.loads(args.set_json), args.note), True)
            elif args.tcmd == "state":
                _out(reg.transition(args.id, args.agent, args.rev, args.to, args.note), True)
            elif args.tcmd == "heartbeat":
                _out(reg.heartbeat(args.id, args.agent), True)
            elif args.tcmd == "release":
                _out(reg.release(args.id, args.agent), True)
            elif args.tcmd == "takeover":
                _out(reg.takeover(args.id, args.agent, args.reason, args.user_approval_note), True)
            elif args.tcmd == "approve":
                _out(reg.record_approval(args.id, args.agent, args.action, args.user_quote), True)
            return 0
        if args.command == "snapshot":
            _out(take_snapshot(reg, repo, args.id, args.agent), True)
            return 0
        if args.command == "evidence":
            ev = Evidence(reg, repo)
            if args.ecmd == "run":
                r = ev.run(args.id, args.agent, args.command_id)
                _out(r, True)
                return 0 if r["status"] == "PASS" else 2
            if args.ecmd == "attach":
                _out(ev.attach(args.id, args.agent, args.path, [c for c in args.criteria.split(",") if c],
                               args.level, args.status, args.attestation, args.note), True)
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
            _out(generate(reg, repo, args.id, args.agent), True)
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
    except HarnessError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 3
    return 3


if __name__ == "__main__":
    sys.exit(main())
