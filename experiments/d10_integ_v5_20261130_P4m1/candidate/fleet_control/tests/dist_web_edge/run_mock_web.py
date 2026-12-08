"""Mock E2E: 실제 Fleet 서버(무수정) + HTTP로 흉내낸 Agent가 state['edge']를 보고 → 조회 API가 그대로 돌려주는지, 대시보드 표시 규칙이
기대대로인지 확인한다. 검증 수준: mock (ROS·Gazebo·브라우저 렌더링 없음). edge 값은 실제 CentralSession·EdgeLinkView 코드로 만든다.
포트: 승인 대역 18500~18519 중 비어 있는 첫 포트(18505부터). 결과·비밀 파일은 새 run 디렉터리에만 쓰고, 토큰 값은 출력하지 않는다."""
import sys as _s; _s.dont_write_bytecode = True  # 하네스 범위 안에 __pycache__를 만들지 않음

import json, os, random, shutil, signal, socket, subprocess, sys, tempfile, time, urllib.error, urllib.request, uuid
from pathlib import Path
FC = Path(__file__).resolve().parents[2]; REPO = FC.parent
sys.path[:0] = [str(FC / "agent/limo_robot_agent"), str(FC / "dist_sim")]
from limo_robot_agent.edge_link import EdgeLinkView
from central_session import CentralSession, Config

OUT = REPO / "experiments/dist_web_edge_backup_20261126_G7w2/runs" / f"run_{time.strftime('%Y%m%dT%H%M%S')}_mock"
OUT.mkdir(parents=True, exist_ok=False)
# 2026-11-26 보강: 시험 토큰(secrets)과 서버 data-dir(auth.json 해시·DB)은 저장소 밖 사용자 런타임 디렉터리에 두고 끝나면 지운다.
# 저장소에는 로그만 남긴다(experiments/는 .gitignore 대상이 아니므로 토큰이 Git·공개 자료에 섞이지 않게).
TMP = Path(tempfile.mkdtemp(prefix="dsweb_", dir=os.environ.get("XDG_RUNTIME_DIR") or None))
R = []
def check(n, ok, d=""):
    R.append(bool(ok)); line = f"[{'PASS' if ok else 'FAIL'}] {n} {d}"; print(line, flush=True)
    with open(OUT / "e2e.log", "a") as f: f.write(line + "\n")
def free(p):
    with socket.socket() as s: return s.connect_ex(("127.0.0.1", p)) != 0
PORT = next(p for p in range(18505, 18520) if free(p))
RID = "dsweb"
env = dict(os.environ, PYTHONPATH=str(FC / "server"), PYTHONDONTWRITEBYTECODE="1")
subprocess.run([sys.executable, "-m", "fleet_server", "init", "--data-dir", str(TMP / "fleet"), "--secrets-dir", str(TMP / "secrets"), "--robots", RID],
               cwd=FC / "server", env=env, check=True, stdout=subprocess.DEVNULL)
srv = subprocess.Popen([sys.executable, "-m", "fleet_server", "serve", "--data-dir", str(TMP / "fleet"), "--bind", "127.0.0.1", "--port", str(PORT), "--offline-after", "3"],
                       cwd=FC / "server", env=env, stdout=open(OUT / "server.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
BASE = f"http://127.0.0.1:{PORT}"
tok = lambda n: (TMP / "secrets" / f"{n}.token").read_text().strip()
def req(method, path, token=None, body=None):
    h = {"Content-Type": "application/json"}
    if token: h["Authorization"] = "Bearer " + token
    r = urllib.request.Request(BASE + path, data=None if body is None else json.dumps(body).encode(), method=method, headers=h)
    try:
        with urllib.request.urlopen(r, timeout=5) as resp: return resp.status, resp.read()
    except urllib.error.HTTPError as e: return e.code, e.read()
def js_view(state):
    code = "const p=require(process.argv[1]);process.stdout.write(JSON.stringify(p.view(JSON.parse(process.argv[2]))))"
    return json.loads(subprocess.run(["node", "-e", code, str(FC / "server/fleet_server/static/edge_panel.js"), json.dumps(state)], capture_output=True, text=True, check=True).stdout)
try:
    t0 = time.time()
    while time.time() - t0 < 15:
        try:
            if req("GET", "/api/v1/health")[0] == 200: break
        except OSError: pass
        time.sleep(0.2)
    check("server_up_on_approved_port", req("GET", "/api/v1/health")[0] == 200, f"port={PORT}")
    agent, viewer, operator = tok(f"agent-{RID}"), tok("viewer"), tok("operator")
    boot = uuid.uuid4().hex
    st, b = req("POST", "/api/v1/agent/hello", agent, {"robot_id": RID, "agent": {"protocol_version": 2, "boot_id": boot, "mode": "mock", "simulated": True, "missions_enabled": False}})
    check("agent_hello", st == 200, f"{st}")
    # 실제 코드로 만든 세 가지 상황: 시작 미승인 → 주행 중 → 링크 단절로 래치
    s = CentralSession(Config(), random.Random(5)); v = EdgeLinkView(stale_after_s=5.0)
    cases = []
    s.on_heartbeat(1.0, 3, 0, 0, 0, "BOOT", 77, 0, False, 0); v.on_message(json.dumps(s.snapshot(1.0))); cases.append(("hold", v.report(), "warn"))
    s.state, s.reason = "ACTIVE", "OK"; s.on_heartbeat(2.0, 9, 1, 0, 3, "ACCEPTED", 77, 0, True, 1); v.on_message(json.dumps(s.snapshot(2.0))); cases.append(("active", v.report(), "ok"))
    s.revoke(3.0, "EDGE_HEARTBEAT_LOST"); s.on_heartbeat(3.0, 12, 1, 0, 5, "LINK_LOST", 77, 2, False, 1); v.on_message(json.dumps(s.snapshot(3.0))); cases.append(("latched", v.report(), "bad"))
    for seq, (name, edge, level) in enumerate(cases, 1):
        st, b = req("POST", "/api/v1/agent/state", agent, {"robot_id": RID, "agent_boot_id": boot, "seq": seq,
                    "state": {"schema_version": 1, "execution": {"active": None, "pending_cancel_ids": []}, "edge": edge}})
        ok_post = st == 200
        st2, body = req("GET", f"/api/v1/robots/{RID}", viewer)
        got = (json.loads(body).get("state") or {}).get("edge") if st2 == 200 else None
        check(f"edge_roundtrip_{name}", ok_post and got == edge, f"post={st} get={st2}")
        pv = js_view({"edge": got}) if got else {}
        check(f"panel_level_{name}", pv.get("level") == level, f"{pv.get('level')} · {pv.get('title')}")
    st, _ = req("GET", "/edge_panel.js", viewer)
    check("panel_script_served", st == 200, f"{st}")
    # 웹에서 Edge 승인·reset을 내리는 경로가 없어야 한다(제안 CP-G07 전까지)
    for path in (f"/api/v1/robots/{RID}/edge/approve", f"/api/v1/robots/{RID}/edge/reset"):
        st, _ = req("POST", path, operator, {})
        check("no_web_edge_control_route", st in (404, 405), f"{path} -> {st}")
finally:
    os.killpg(srv.pid, signal.SIGTERM)
    try: srv.wait(5)
    except subprocess.TimeoutExpired: os.killpg(srv.pid, signal.SIGKILL); srv.wait()
    time.sleep(0.3)
    shutil.rmtree(TMP, ignore_errors=True)
check("server_stopped_port_released", free(PORT) and srv.poll() is not None, f"port={PORT}")
check("no_secrets_left_in_repo_or_tmp", not TMP.exists() and not any(OUT.rglob("*.token")) and not (OUT / "fleet").exists())
res = "ALL_PASS" if all(R) else "SOME_FAIL"; print(res, sum(R), "/", len(R))
with open(OUT / "e2e.log", "a") as f: f.write(f"{res} {sum(R)}/{len(R)}\n")
sys.exit(0 if all(R) else 1)
