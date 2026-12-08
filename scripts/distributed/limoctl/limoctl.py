#!/usr/bin/env python3
"""limoctl — 실행 프로파일 공통 인터페이스 (EXECUTION_PROFILE_CONTRACT 구현, 2026-11-26).

새 프레임워크가 아니라 기존 도구를 한 이름 아래 묶는 얇은 CLI다:
  - 실행 대상은 기존 launch·노드·스크립트(edge_command_gate, F4·relay·slam_toolbox, sim_diff launch, claude-02 run_dist_sim.sh)
  - 서비스 목록은 기존 로봇 supervisor 설정 형식과 같은 모양(실차 계획은 supervisor.check_config로 검증)
  - 프로세스 소유권 방식은 claude-02 run_dist_sim.sh(pgid 기록 + 환경 표식 누수 검사)와 같고, PID 재사용 확인(starttime)을 더했다.

명령
  profiles                         사용 가능한 프로파일과 상태(available | plan_only | blocked)
  validate  -p P [옵션]            설정 검증 → Effective Configuration·해시 출력(검증 실패 시 종료 코드 2)
  plan      -p P [옵션]            실제 실행 계획(서비스·명령·환경·도메인), 실차는 supervisor 형식 검증 포함
  preflight -p P [옵션] [--peer F] 실행 전 점검(OK/WARN/BLOCK/UNVERIFIED + 검증 수준). --peer: 상대 호스트 effective config와 계약 비교
  up        -p P [옵션] [--replace RUN_DIR]   실행(차단 시 아무것도 시작하지 않음). --replace: 기존 실행을 안전 정지·종료 후 새로 시작
  status    RUN_DIR [--graph]      실행 상태(run_profile 구조). --graph: 실행 중 그래프 점검(P07R/P10R/P11R/P17) 재실행
  down      RUN_DIR                안전 정지(Edge 승인 철회) → 이 실행의 프로세스만 정리 → 누수 검사
  runs                             이 호스트의 limoctl 실행 목록
  compare   A.json B.json          두 effective config의 공유 계약 비교(Edge↔Central). 다르면 종료 코드 2
옵션: --overlay FILE(여러 번), --set key=value(여러 번), --host-config FILE(호스트 로컬: 경로·장치·비밀 참조), --json
종료 코드: 0 정상, 1 경고·누수, 2 검증/차단, 3 시작 실패(정리됨), 4 전환 실패
안전: 이 도구는 주행 승인 API를 제공하지 않는다. drive 프로파일 선택은 주행 승인이 아니며 drive 프로파일은 실행되지 않는다(BLOCKED).
"""
import argparse
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from limo_profile import config as C  # noqa: E402
from limo_profile import plans as PL  # noqa: E402
from limo_profile import preflight as PF  # noqa: E402
from limo_profile import runner as R  # noqa: E402


def _common(p):
    p.add_argument("-p", "--profile", required=True)
    p.add_argument("--overlay", action="append", default=[])
    p.add_argument("--set", action="append", default=[], dest="sets")
    p.add_argument("--host-config", default=os.environ.get("LIMOCTL_HOST_CONFIG"))
    p.add_argument("--json", action="store_true")


def _print(obj, as_json):
    if as_json or not isinstance(obj, (str,)):
        print(json.dumps(obj, ensure_ascii=False, indent=1, default=str))
    else:
        print(obj)


def _table(report):
    lines = [f"profile={report['profile']} phase={report['phase']} role={report['role']} STATUS={report['status']}",
             f"contract_hash={report.get('contract_hash')} host_hash={report.get('host_hash')}"]
    for r in report["results"]:
        lines.append(f"  {r['status']:10s} {r['code']:5s} [{r['level']:13s}] {r['title']} — {r['detail'][:260]}")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="limoctl", description=__doc__.split("\n")[1])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("profiles")
    for name in ("validate", "plan", "preflight", "up"):
        sp = sub.add_parser(name)
        _common(sp)
        if name == "preflight":
            sp.add_argument("--peer", help="상대 호스트의 effective_config.json(validate --json 출력)")
        if name == "up":
            sp.add_argument("--replace", help="정지 후 교체할 기존 limoctl 실행 폴더")
            sp.add_argument("--ready-timeout", type=float, default=90.0)
    for name in ("status", "down"):
        sp = sub.add_parser(name)
        sp.add_argument("run_dir")
        if name == "status":
            sp.add_argument("--graph", action="store_true")
    sp = sub.add_parser("runs")
    sp.add_argument("--host-config", default=os.environ.get("LIMOCTL_HOST_CONFIG"))
    sp = sub.add_parser("compare")
    sp.add_argument("a")
    sp.add_argument("b")
    a = ap.parse_args(argv)

    bundle = C.load_bundle()
    if a.cmd == "profiles":
        rows = []
        for n, p in bundle["profiles"]["profiles"].items():
            rows.append({"profile": n, "status": p["status"], "motor_path": p["motor_path"], "clock": p["clock"],
                         "description": p["description"], "blocked_by": p.get("blocked_by", [])})
        _print(rows, True)
        return 0
    if a.cmd == "compare":
        A, B = R.read_json(a.a), R.read_json(a.b)
        diffs = C.compare_contracts(A, B)
        _print({"same_contract": not diffs, "a_contract_hash": A["contract_hash"], "b_contract_hash": B["contract_hash"],
                "a_host_hash": A["host_hash"], "b_host_hash": B["host_hash"], "differences": diffs}, True)
        return 2 if diffs else 0
    if a.cmd == "runs":
        host = C.load_host(a.host_config) if a.host_config else {}
        _print(R.list_runs(host), True)
        return 0
    if a.cmd == "status":
        st = R.status(a.run_dir)
        if st is None:
            print(f"limoctl 실행 폴더가 아님: {a.run_dir}")
            return 2
        if a.graph:
            r = R.Run(a.run_dir)
            plan = R.read_json(r.dir / "plan.json", {})
            eff = R.read_json(r.dir / "effective_config.json", {})
            env = dict(plan["services"][0].get("env") or {}, PATH=os.environ.get("PATH", ""), HOME=os.environ.get("HOME", "/tmp"))
            st["graph_checks"] = PF.runtime(r.execf(env), plan, eff, R.marked_pids(r.id))
        _print(st, True)
        return 0 if st["state"] in ("RUNNING", "STOPPED") else 1
    if a.cmd == "down":
        return R.down(a.run_dir)

    try:
        host = C.load_host(a.host_config) if a.host_config else {}
        cli_set = C.parse_set(a.sets)
    except C.ConfigError as e:
        _print({"status": "BLOCK", "errors": e.errors}, True)
        return 2
    if a.cmd == "validate":
        try:
            eff = C.build_effective(a.profile, bundle, a.overlay, cli_set, host)
        except C.ConfigError as e:
            _print({"profile": a.profile, "valid": False, "errors": e.errors}, True)
            return 2
        _print(eff, True)
        return 0
    if a.cmd in ("plan", "preflight"):
        peer = R.read_json(a.peer) if getattr(a, "peer", None) else None
        report, eff, plan = PF.static_and_host(a.profile, bundle, a.overlay, cli_set, host, peer=peer, for_up=False)
        if a.cmd == "preflight":
            _print(report if a.json else _table(report), a.json)
            return 2 if report["status"] == "BLOCK" else (1 if report["status"] in ("WARN", "UNVERIFIED") else 0)
        if plan is None:
            _print({"profile": a.profile, "plan": None, "preflight": report}, True)
            return 2
        out = {"profile": a.profile, "contract_hash": eff["contract_hash"], "preflight_status": report["status"], "plan": plan}
        if plan["runner"].startswith("real_"):
            out["supervisor_check"] = _supervisor_check(plan)
        _print(out, True)
        return 0
    if a.cmd == "up":
        rc, run_dir = R.up(a.profile, bundle, a.overlay, cli_set, host, replace=a.replace, ready_timeout=a.ready_timeout)
        if run_dir:
            print(f"run_dir={run_dir}")
        return rc
    return 2


def _supervisor_check(plan):
    """실차 계획을 기존 로봇 supervisor의 설정 검증(check_config)에 통과시킨다(코드 import만, 수정 없음)."""
    sup = C.REPO_ROOT / "fleet_control/agent/limo_robot_agent/limo_robot_agent/supervisor.py"
    if not sup.is_file():
        return {"ok": None, "error": "supervisor.py 없음 — UNVERIFIED"}
    import importlib.util
    spec = importlib.util.spec_from_file_location("limo_supervisor", sup)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    cfg = PL.supervisor_view(plan)
    errs = mod.check_config(cfg)
    return {"ok": not errs, "errors": errs, "services": [s["name"] for s in cfg["services"]]}


if __name__ == "__main__":
    sys.exit(main())
