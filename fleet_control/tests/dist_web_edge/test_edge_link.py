"""단위 시험: Agent의 EdgeLinkView(state['edge'])와 대시보드 EdgePanel.view() 표시 규칙. 검증 수준: unit (ROS·서버·브라우저 없음).
JS는 Node로 순수 함수 view()만 실행한다(실제 브라우저 렌더링은 이 시험 범위가 아님)."""
import sys as _s; _s.dont_write_bytecode = True  # 하네스 범위 안에 __pycache__를 만들지 않음

import json, subprocess, sys
from pathlib import Path
FC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(FC / "agent/limo_robot_agent"), str(FC / "dist_sim")]
from limo_robot_agent.edge_link import EdgeLinkView
from central_session import CentralSession, Config
import random

R = []
def check(n, ok, d=""): R.append(bool(ok)); print(f"[{'PASS' if ok else 'FAIL'}] {n} {d}")
def js_view(state):
    code = "const p=require(process.argv[1]);process.stdout.write(JSON.stringify(p.view(JSON.parse(process.argv[2]))))"
    out = subprocess.run(["node", "-e", code, str(FC / "server/fleet_server/static/edge_panel.js"), json.dumps(state)], capture_output=True, text=True, check=True)
    return json.loads(out.stdout)

def run_checks():
    """모든 확인을 실행한다. import만으로는 아무것도 실행하지 않는다(pytest 수집 중 SystemExit 방지)."""
    R.clear()
    v = EdgeLinkView()
    check("not_configured_without_topic", v.report(0.0)["status"] == "NOT_CONFIGURED")
    check("panel_not_configured", js_view({"edge": v.report(0.0)})["level"] == "none")
    # 실제 CentralSession 스냅샷을 그대로 흘려 계약을 맞춘다(필드 이름을 손으로 지어내지 않음)
    s = CentralSession(Config(), random.Random(3)); s.on_heartbeat(10.0, 5, 1, 0, 0, "BOOT", 99, 0, False, 0)
    v.on_message(json.dumps(s.snapshot(10.0)), now=10.0); r = v.report(10.2)
    check("hold_needs_approval", r["status"] == "HOLD_NEEDS_APPROVAL" and r["reason"] == "NOT_APPROVED" and r["edge_local_reset_required"] is False, json.dumps(r))
    p = js_view({"edge": r}); check("panel_hold_warn", p["level"] == "warn" and "재승인" in p["title"] and "자동 재개는 없습니다" in p["next"], json.dumps(p, ensure_ascii=False))
    s.on_heartbeat(11.0, 9, 1, 0, 5, "LINK_LOST", 99, 2, False, 0); s.revoke(11.0, "EDGE_HEARTBEAT_LOST")
    v.on_message(json.dumps(s.snapshot(11.0)), now=11.0); r = v.report(11.1); p = js_view({"edge": r})
    check("latched_requires_local_reset", r["edge_local_reset_required"] is True and "로컬 reset" in p["next"] and p["level"] == "bad", json.dumps(p, ensure_ascii=False))
    r = v.report(13.0); p = js_view({"edge": r})
    check("stale_report_marked", r["status"] == "STALE" and p["level"] == "bad", r["status"])
    v.on_message("not json"); v.on_message("[1,2]")
    check("bad_messages_counted_not_crash", v.report(13.0)["bad_messages"] == 2)
    html = (FC / "server/fleet_server/static/index.html").read_text(); app = (FC / "server/fleet_server/static/app.js").read_text()
    panel = (FC / "server/fleet_server/static/edge_panel.js").read_text()
    check("panel_included_and_mounted", 'src="edge_panel.js"' in html and "window.EdgePanel.mount(" in app)
    check("panel_has_no_control_path", "<button" not in panel and "request" not in panel.replace("request:", "") and "fetch(" not in panel, "읽기 전용(버튼·요청 없음)")
    v = EdgeLinkView()
    v.on_message(json.dumps({"adapter_state": "ACTIVE", "reason": "x" * 100000}), now=1.0)
    check("oversize_message_dropped", v.report(1.1)["status"] == "NOT_CONFIGURED" and v.bad_messages == 1)
    v.on_message(json.dumps({"adapter_state": "y" * 500, "reason": {"nested": 1}, "generation": 10**400, "edge_heartbeat_age_s": float("nan")}), now=1.0)
    r = v.report(1.1)
    check("report_fields_bounded", len(r["status"]) == 120 and r["reason"] is None and r["generation"] is None and r["edge_heartbeat_age_s"] is None
          and len(json.dumps(r, allow_nan=False)) < 2048)
    return list(R)


def test_edge_link():
    results = run_checks()
    assert len(results) == 11 and all(results), f"{sum(results)}/{len(results)} (출력의 [FAIL] 줄 확인)"


if __name__ == "__main__":
    results = run_checks()
    print("ALL_PASS" if all(results) else "SOME_FAIL", sum(results), "/", len(results)); sys.exit(0 if all(results) else 1)
