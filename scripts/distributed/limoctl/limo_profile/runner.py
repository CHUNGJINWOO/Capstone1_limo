"""실행 관리: up / status / down — 이 도구가 만든 프로세스만 소유·정리한다.

## 소유권 모델 (다른 에이전트·사용자의 프로세스를 절대 건드리지 않기 위한 장치)
1. 실행마다 run_id와 run_dir을 만든다. 모든 서비스 프로세스는 환경 변수 `LIMO_RUN_ID=<run_id>`를 물려받는다(표식).
2. 서비스는 각자 새 세션(setsid)으로 시작 → 프로세스 그룹 ID(pgid) = 자기 PID. 그룹 단위로 신호를 보내 자식(ros2 launch의 노드들)까지 정리한다.
3. `processes.json`에 (이름, pid, pgid, 커널 시작 시각 starttime)을 기록한다. 신호를 보내기 전에 **세 가지를 모두 확인**한다:
   PID가 살아 있고 · starttime이 기록과 같고(PID 재사용 방지) · 환경에 우리 run_id 표식이 있다. 하나라도 다르면 건드리지 않는다.
4. 종료 후 /proc 전체에서 표식을 가진 잔여 프로세스를 찾는다(누수 검사). 표식이 있는 것만 우리 것으로 보고 정리한다.

## 격리
노트북 실행은 비특권 netns(`unshare -rn`, loopback만)에서 한다(승인된 격리 방식). "holder" 프로세스가 netns와 잠금(flock)을 쥐고 있고,
서비스는 `nsenter`로 그 netns에 들어가 실행된다. holder가 죽으면 잠금이 풀린다(커널이 fd를 닫음) → 잠금이 남아 다음 실행을 막는 일이 없다.
netns와 ROS 도메인만으로 장치·SHM·모터 권한이 통제된다고 가정하지 않는다: SHM은 끄고(UDP 전용), 장치 fd·드라이버 노드는 preflight가 따로 본다.

## 실패 처리
- 시작 중 어느 서비스든 준비되지 않으면(종료·준비 토픽 없음·시간 초과) **이 실행이 시작한 것만** 역순으로 정리하고 FAILED로 남긴다.
- 실행 직후 그래프 점검(P07R 등)이 BLOCK이면 즉시 정리한다(fail-closed).
- 자동 재시작은 하지 않는다(재시작으로 이전 승인·상태가 되살아나지 않게; 승인은 Edge가 새로 받아야 한다).
"""
import fcntl  # noqa: F401  (holder 코드 문자열에서 사용)
import json
import os
import secrets
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

from . import config as C
from . import preflight as PF

HOLDER_CODE = r"""
import fcntl, json, os, signal, subprocess, sys, time
run_dir, names = sys.argv[1], sys.argv[2:]
fds, got, err = [], [], None
for n in names:
    fd = os.open(n, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB); fds.append(fd); got.append(n)
    except BlockingIOError:
        err = f"lock busy: {n}"; break
if err is None and os.environ.get("LIMO_NETNS") == "1":
    subprocess.run(["ip", "link", "set", "lo", "up"], check=False)
json.dump({"pid": os.getpid(), "ok": err is None, "locks": got, "error": err}, open(os.path.join(run_dir, "holder.json"), "w"))
if err is not None:
    sys.exit(3)
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
while True:
    time.sleep(3600)
"""


def now_utc():
    return datetime.now(timezone.utc).isoformat()


def host_boot_id():
    try:
        with open("/proc/sys/kernel/random/boot_id") as f:
            return f.read().strip()
    except OSError:
        return None


def starttime(pid):
    """커널이 기록한 프로세스 시작 시각(부팅 후 clock tick). PID 재사용을 구별한다."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            stat = f.read()
        return int(stat.rsplit(")", 1)[1].split()[19])
    except (OSError, IndexError, ValueError):
        return None


def has_marker(pid, run_id):
    try:
        with open(f"/proc/{pid}/environ", "rb") as f:
            return f"LIMO_RUN_ID={run_id}".encode() in f.read().split(b"\0")
    except OSError:
        return False


def is_ours(rec, run_id):
    """기록된 프로세스가 지금도 '우리가 시작한 그 프로세스'인지(살아 있음·시작 시각 일치·표식)."""
    pid = rec["pid"]
    return os.path.exists(f"/proc/{pid}") and starttime(pid) == rec["starttime"] and has_marker(pid, run_id)


def marked_pids(run_id):
    """이 실행의 표식을 가진 모든 프로세스(자손 포함). 누수 검사와 장치 fd 검사에 쓴다."""
    out = []
    for e in Path("/proc").glob("[0-9]*"):
        pid = int(e.name)
        if pid != os.getpid() and has_marker(pid, run_id):
            out.append(pid)
    return sorted(out)


def run_root(host):
    return Path(os.path.expanduser((host or {}).get("paths", {}).get("run_root", "~/.local/state/limoctl/runs")))


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, ensure_ascii=False, indent=1, default=str) + "\n", encoding="utf-8")


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


class Run:
    """run_dir 하나에 대한 조작(상태 파일은 전부 run_dir 안)."""

    def __init__(self, run_dir):
        self.dir = Path(run_dir)
        self.id = self.dir.name

    # ---------------------------------------------------------------- 상태 파일
    def meta(self):
        return read_json(self.dir / "run_meta.json", {})

    def procs(self):
        return read_json(self.dir / "processes.json", [])

    def set_state(self, state, **extra):
        m = self.meta()
        m.update(state=state, state_at=now_utc(), **extra)
        write_json(self.dir / "run_meta.json", m)

    def holder(self):
        return read_json(self.dir / "holder.json", {})

    # ---------------------------------------------------------------- netns 안에서 명령 실행
    def execf(self, env):
        """preflight.runtime이 쓰는 실행기: holder의 netns에 들어가 ROS CLI를 실행."""
        h = self.holder()

        def run(argv, timeout):
            pre = ["nsenter", "-t", str(h["pid"]), "-U", "-n", "--preserve-credentials", "--"] if self.meta().get("netns") else []
            setup = self.meta().get("ros_setup") or "/opt/ros/humble/setup.bash"
            cmd = pre + ["bash", "-c", f"set +u; source {setup}; exec " + " ".join(argv)]
            try:
                p = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=timeout)
                return p.returncode, p.stdout
            except subprocess.TimeoutExpired:
                return 124, ""
        return run


def plan_all(profile, bundle, overlays, cli_set, host, peer=None, for_up=False, run_dir=None):
    return PF.static_and_host(profile, bundle, overlays, cli_set, host, peer=peer, for_up=for_up, run_dir=run_dir)


def up(profile, bundle, overlays=(), cli_set=None, host=None, replace=None, out=print, ready_timeout=90):
    """실행. 반환: (종료 코드, run_dir 또는 None). 0 = RUNNING, 2 = preflight 차단(프로세스 없음), 3 = 시작 실패(정리됨)."""
    if replace:
        rc = switch_stop(Path(replace), out)
        if rc != 0:
            out(f"[up] 이전 실행 {replace} 정지 실패 — 새 실행을 시작하지 않는다")
            return 4, None
    root = run_root(host)
    root.mkdir(parents=True, exist_ok=True)
    run_id = f"{datetime.now().strftime('%Y%m%dT%H%M%S')}_{profile}_{secrets.token_hex(2)}"
    run_dir = root / run_id
    report, eff, plan = plan_all(profile, bundle, overlays, cli_set, host, for_up=True, run_dir=str(run_dir))
    if report["status"] == "BLOCK" or eff is None:
        out(f"[up] preflight BLOCK — 아무것도 시작하지 않음: " + "; ".join(f"{r['code']} {r['detail']}" for r in report["results"] if r["status"] == "BLOCK"))
        return 2, None
    if report["status"] == "UNVERIFIED" and eff["contract"]["derived"]["motor_path"] != "none":
        out("[up] 모터 경로가 있는 프로파일에서 확인 못 한 항목이 있어 시작하지 않음(UNVERIFIED → BLOCK)")
        return 2, None
    run_dir.mkdir(parents=False, exist_ok=False)  # 같은 run_dir 재사용 금지(덮어쓰기 금지)
    r = Run(run_dir)
    (run_dir / "roslog").mkdir()
    write_json(run_dir / "effective_config.json", eff)
    write_json(run_dir / "plan.json", plan)
    write_json(run_dir / "preflight_pre.json", report)
    netns = bool(eff["contract"]["config"]["transport"]["netns_isolation"])
    sv = PF.source_version()
    meta = {  # 블랙박스·rosbag 공통 메타데이터(연결 키: run_id, host_boot_id, profile, contract_hash, source version)
        "run_id": run_id, "profile": profile, "state": "STARTING", "started_utc": now_utc(), "host_boot_id": host_boot_id(),
        "contract_hash": eff["contract_hash"], "host_hash": eff["host_hash"], "safety_floor_hash": eff["contract"]["safety_floor_hash"],
        "interfaces": eff["contract"]["interfaces"], "source_version": sv, "domains": plan["domains"], "netns": netns,
        "ign_partition": next((s["env"].get("IGN_PARTITION") for s in plan["services"] if s.get("env", {}).get("IGN_PARTITION")), None),
        "ros_setup": "/opt/ros/humble/setup.bash", "limoctl_pid": os.getpid(),
    }
    write_json(run_dir / "run_meta.json", meta)
    # holder: netns + 잠금
    rid = eff["contract"]["config"]["robot"]["robot_id"]
    locks = [str(PF.lock_dir() / f"robot-{rid}.lock")] + [str(PF.lock_dir() / f"domain-{d}.lock") for d in plan["domains"].values() if d is not None]
    henv = dict(os.environ, LIMO_RUN_ID=run_id, LIMO_NETNS="1" if netns else "0")
    hcmd = (["unshare", "-rn"] if netns else []) + [sys.executable, "-c", HOLDER_CODE, str(run_dir), *locks]
    with open(run_dir / "holder.log", "w") as hlog:
        hp = subprocess.Popen(hcmd, env=henv, start_new_session=True, stdout=subprocess.DEVNULL, stderr=hlog)
    for _ in range(50):
        if (run_dir / "holder.json").exists() or hp.poll() is not None:
            break
        time.sleep(0.1)
    h = r.holder()
    if not h.get("ok"):
        out(f"[up] 잠금 실패: {h.get('error') or hp.poll()} — 다른 실행이 같은 로봇·도메인을 쓰는 중")
        r.set_state("FAILED", reason=f"lock: {h.get('error')}")
        return 3, run_dir
    write_json(run_dir / "processes.json", [{"name": "_holder", "pid": h["pid"], "pgid": os.getpgid(h["pid"]), "starttime": starttime(h["pid"]),
                                              "stop_rank": 99}])
    for path, spec in (plan.get("generated_files") or {}).items():
        _generate(path, spec)
    # 서비스를 순서대로 시작
    started = []
    for s in plan["services"]:
        if s.get("available") is False:
            out(f"[up] {s['name']} 실행 불가: {s.get('reason')}")
            _rollback(r, out, f"service unavailable: {s['name']}")
            return 3, run_dir
        env = dict(s.get("env") or {})
        env.setdefault("PATH", os.environ.get("PATH", "/usr/bin:/bin"))
        env.setdefault("HOME", os.environ.get("HOME", "/tmp"))
        env["LIMO_RUN_ID"] = run_id
        if env.get("XDG_RUNTIME_DIR") is None and os.environ.get("XDG_RUNTIME_DIR"):
            env["XDG_RUNTIME_DIR"] = os.environ["XDG_RUNTIME_DIR"]
        pre = ["nsenter", "-t", str(h["pid"]), "-U", "-n", "--preserve-credentials", "--"] if netns else []
        log = open(run_dir / f"{s['name']}.log", "wb")
        p = subprocess.Popen(pre + s["cmd"], env=env, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
        log.close()
        rec = {"name": s["name"], "pid": p.pid, "pgid": p.pid, "starttime": None, "stop_rank": s.get("stop_rank", 5),
               "delegate": s.get("delegate"), "down_cmd": s.get("down_cmd"), "env": {k: env[k] for k in env if k.startswith(("ROS_", "RMW", "LIMO_", "DS_", "IGN_", "FASTRTPS"))}}
        for _ in range(20):
            rec["starttime"] = starttime(p.pid)
            if rec["starttime"]:
                break
            time.sleep(0.05)
        procs = r.procs()
        procs.append(rec)
        write_json(run_dir / "processes.json", procs)
        started.append(rec)
        ok, why = _wait_ready(r, s, p, env, ready_timeout)
        if not ok:
            out(f"[up] {s['name']} 준비 실패: {why} — 이 실행이 시작한 프로세스만 정리")
            _rollback(r, out, f"{s['name']}: {why}")
            return 3, run_dir
        out(f"[up] {s['name']} READY ({why})")
    # 실행 직후 그래프 점검(fail-closed)
    renv = dict(plan["services"][0].get("env") or {}, PATH=os.environ.get("PATH", ""), HOME=os.environ.get("HOME", "/tmp"))
    post = PF.runtime(r.execf(renv), plan, eff, marked_pids(run_id))
    rep = {"profile": profile, "phase": "post_start", "status": PF.overall(post), "results": post, "checked_at": time.time()}
    write_json(run_dir / "preflight_post.json", rep)
    if rep["status"] == "BLOCK":
        out("[up] 실행 직후 점검 BLOCK — 정리: " + "; ".join(f"{x['code']} {x['detail']}" for x in post if x["status"] == "BLOCK"))
        _rollback(r, out, "post-start preflight BLOCK")
        return 3, run_dir
    r.set_state("RUNNING")
    write_json(run_dir / "run_profile.json", run_profile(r))
    out(f"[up] RUNNING run_id={run_id} contract_hash={eff['contract_hash'][:16]} post={rep['status']}")
    return 0, run_dir


def _generate(path, spec):
    """실행 폴더에만 파생 파일을 만든다(원본 YAML 무수정). 현재: slam 파라미터의 scan_topic만 바꾼 사본(기존 run_replay.sh와 같은 변환)."""
    src = C.REPO_ROOT / spec["from"]
    text = src.read_text(encoding="utf-8")
    import re
    out = re.sub(r"^(\s*scan_topic:\s*).*$", r"\g<1>/scan_slam", text, flags=re.M)
    Path(path).write_text(f"# 생성: {spec['from']} + {spec['transform']} (limoctl, 원본 무수정)\n" + out, encoding="utf-8")


def _wait_ready(r, s, p, env, timeout):
    ready = s.get("ready") or {}
    t_end = time.time() + max(float(ready.get("after_s", 1.0)), 0.5)
    while time.time() < t_end:
        if p.poll() is not None and not s.get("delegate"):
            return False, f"프로세스 종료(코드 {p.returncode})"
        time.sleep(0.2)
    if s.get("delegate"):
        rc = p.wait(timeout=60)  # 위임 도구의 up은 스스로 백그라운드 프로세스를 띄우고 끝난다
        if rc != 0:
            return False, f"위임 도구 up 실패(코드 {rc})"
        return True, "위임 도구 up 완료"
    topics = ready.get("topics") or []
    if not topics:
        return True, "프로세스 유지"
    execf = r.execf(dict(env, PATH=os.environ.get("PATH", "")))
    deadline = time.time() + timeout
    missing = list(topics)
    while time.time() < deadline:
        if p.poll() is not None and not s.get("finite"):
            return False, f"프로세스 종료(코드 {p.returncode})"
        missing = []
        for t in topics:
            info = PF.G.topic_info(execf, t)
            if not info or not info["publishers"]:
                missing.append(t)
        if not missing:
            return True, f"토픽 발행 확인 {topics}"
        time.sleep(1.0)
    return False, f"준비 토픽 없음 {missing}({timeout} s)"


def _signal_group(rec, run_id, sig):
    if not is_ours(rec, run_id):
        return False
    try:
        os.killpg(rec["pgid"], sig)
        return True
    except ProcessLookupError:
        return False


def _stop_records(r, recs, out, grace=8.0):
    """기록 순서대로 정지: 위임 도구는 그 도구의 down, 나머지는 그룹에 INT → TERM → KILL. 우리 것이 아니면 건드리지 않는다."""
    skipped = []
    for rec in recs:
        if rec.get("down_cmd"):
            env = dict(os.environ, **(rec.get("env") or {}))
            pre = ["nsenter", "-t", str(r.holder().get("pid")), "-U", "-n", "--preserve-credentials", "--"] if r.meta().get("netns") else []
            subprocess.run(pre + rec["down_cmd"], env=env, capture_output=True, timeout=60)
        if not is_ours(rec, r.id):
            if os.path.exists(f"/proc/{rec['pid']}") and starttime(rec["pid"]) != rec["starttime"]:
                skipped.append(f"{rec['name']} pid {rec['pid']}: PID 재사용(다른 프로세스) — 건드리지 않음")
            continue
        for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            if not _signal_group(rec, r.id, sig):
                break
            t_end = time.time() + wait
            while time.time() < t_end and is_ours(rec, r.id):
                time.sleep(0.1)
            if not is_ours(rec, r.id):
                break
    for s_ in skipped:
        out(f"[down] {s_}")
    return skipped


def _rollback(r, out, reason):
    recs = sorted(r.procs(), key=lambda x: x.get("stop_rank", 5))
    _stop_records(r, recs, out, grace=4.0)
    leaks = _leak_cleanup(r, out)
    r.set_state("FAILED", reason=reason, leaks_after_cleanup=leaks)


def _leak_cleanup(r, out):
    """표식을 가진 잔여 프로세스를 찾아 정리(표식 = 이 실행이 만든 것). 반환: 정리 후에도 남은 수."""
    left = marked_pids(r.id)
    cmds = {}
    for pid in left:
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmds[pid] = f.read().replace(b"\0", b" ").decode(errors="replace")[:200]
        except OSError:
            cmds[pid] = None
    if left:
        out(f"[down] 잔여 프로세스 {len(left)}개(표식 LIMO_RUN_ID={r.id}) — 정리")
        for pid in left:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(0.5)
    remain = marked_pids(r.id)
    write_json(r.dir / "leak_check.json", {"found": left, "found_cmdlines": cmds, "remaining": remain, "checked_utc": now_utc()})
    return len(remain)


def down(run_dir, out=print):
    r = Run(run_dir)
    if not (r.dir / "run_meta.json").exists():
        out(f"[down] limoctl 실행 폴더가 아님: {run_dir}")
        return 2
    r.set_state("STOPPING")
    _safe_stop(r, out)
    recs = sorted(r.procs(), key=lambda x: x.get("stop_rank", 5))
    _stop_records(r, recs, out)
    remain = _leak_cleanup(r, out)
    r.set_state("STOPPED" if remain == 0 else "STOPPED_WITH_LEAKS", leaks_remaining=remain)
    out(f"[down] {r.id}: {'STOPPED' if remain == 0 else 'LEAKS ' + str(remain)}")
    return 0 if remain == 0 else 1


def _safe_stop(r, out):
    """안전 정지: Edge Gate가 있으면 먼저 주행 승인을 철회한다(정지 방향의 조작이라 승인 출처가 필요 없다). 실패해도 정지는 계속한다."""
    plan = read_json(r.dir / "plan.json", {})
    if any(s["name"] == "edge_command_gate" for s in plan.get("services", [])) and r.holder().get("pid"):
        env = dict(plan["services"][0].get("env") or {}, PATH=os.environ.get("PATH", ""), HOME=os.environ.get("HOME", "/tmp"))
        rc, text = r.execf(env)(["ros2", "service", "call", "/edge/revoke_drive", "std_srvs/srv/Trigger"], 15)
        out(f"[down] 안전 정지: /edge/revoke_drive rc={rc} {'(승인 없음 또는 이미 철회)' if 'NOT_APPROVED' in text else ''}".rstrip())


def switch_stop(run_dir, out):
    """프로파일 전환의 앞 절반: 기존 실행 안전 정지 → 종료 → 누수 없음 확인. 우리 실행이 아니면 거부."""
    r = Run(run_dir)
    if not (r.dir / "run_meta.json").exists():
        out(f"[switch] limoctl 실행이 아님: {run_dir} — 다른 실행은 정지하지 않는다")
        return 2
    return down(run_dir, out)


def status(run_dir):
    r = Run(run_dir)
    m = r.meta()
    if not m:
        return None
    svc = []
    for rec in r.procs():
        alive = is_ours(rec, r.id)
        svc.append({"name": rec["name"], "pid": rec["pid"], "alive": alive})
    dead = [s["name"] for s in svc if not s["alive"] and s["name"] != "_holder"]
    plan = read_json(r.dir / "plan.json", {})
    finite = {s["name"] for s in plan.get("services", []) if s.get("finite") or s.get("delegate")}
    state = m.get("state")
    if state == "RUNNING" and [d for d in dead if d not in finite]:
        state = "DEGRADED"  # 비정상 종료 감지(자동 재시작 없음)
    rp = run_profile(r)
    rp["state"] = state
    rp["services"] = svc
    return rp


def run_profile(r):
    """웹(claude-02 합의)·블랙박스용 읽기 전용 구조. 변경 API는 없다."""
    m = r.meta()
    eff = read_json(r.dir / "effective_config.json", {})
    pre = read_json(r.dir / "preflight_pre.json", {})
    post = read_json(r.dir / "preflight_post.json", {})
    role = pre.get("role", "single_host")
    blocks = [{"code": x["code"], "reason": x["detail"][:200]} for rep in (pre, post) for x in rep.get("results", []) if x["status"] in ("BLOCK", "UNVERIFIED")]
    worst = PF.overall([{"status": s} for s in (pre.get("status", "UNVERIFIED"), post.get("status", "UNVERIFIED"))])
    started = m.get("started_utc")
    age = None
    if started:
        age = round(time.time() - datetime.fromisoformat(started).timestamp(), 1)
    return {
        "run_id": r.id, "profile": m.get("profile"), "state": m.get("state"), "config_hash": m.get("contract_hash"),
        "host_hash": m.get("host_hash"), "safety_floor_hash": m.get("safety_floor_hash"),
        "contract_source_hash": (m.get("interfaces") or {}).get("edge_contract_source_hash"),
        "link_frame_version": (m.get("interfaces") or {}).get("link_frame_version"),
        "source_version": m.get("source_version"), "host_boot_id": m.get("host_boot_id"), "domains": m.get("domains"),
        "motor_path": (eff.get("contract") or {}).get("derived", {}).get("motor_path"),
        "preflight": {"status": worst, role: {"status": worst, "blocks": blocks}}, "age_s": age,
    }


def list_runs(host):
    root = run_root(host)
    out = []
    for d in sorted(root.glob("*")) if root.exists() else []:
        m = read_json(d / "run_meta.json", {})
        if m:
            out.append({"run_id": d.name, "profile": m.get("profile"), "state": m.get("state"), "dir": str(d)})
    return out
