"""Preflight — 실행 전(정적·호스트) 점검과 실행 직후(ROS 그래프) 점검.

## 결과 형식
각 항목: {code, title, status, level, detail}
  status: OK | WARN | BLOCK | UNVERIFIED
     UNVERIFIED = "검사하지 못했다"(도구 부재·권한 없음·아직 실행 전). **OK로 바꾸지 않는다.** 모터 경로가 있는 프로파일(locked·drive)에서는
     필수 항목의 UNVERIFIED를 BLOCK으로 승격한다.
  level : static(설정·파일만) | host(이 호스트의 자원·포트·프로세스) | runtime_graph(실행 중 ROS 그래프) | peer(Edge↔Central 계약 비교)
전체 status: BLOCK > UNVERIFIED > WARN > OK 중 가장 나쁜 것.

## 항목 (EXECUTION_PROFILE_CONTRACT §8.2의 P01~P12를 구현하고 P13~P17을 추가)
 P01 스키마·필수 키·모르는 키        P02 타입·단위·범위         P03 안전 floor(방향 규칙·해시)   P04 설정 간 호환성
 P05 Domain ID 할당·Namespace       P06 포트·UDP 대역·SHM·IGN_PARTITION 점유                  P07 모터 경로(실제 vs 가상)
 P08 실행 환경 변수                 P09 중복 실행(로봇·도메인 잠금)                            P10 TF·/map 발행 권한
 P11 센서·필수 노드·실행 파일       P12 CPU·메모리·디스크·GPU   P13 알고리즘 속도 한계 ⊆ Edge 안전 한계(CP-G09)
 P14 소스·인터페이스 계약 버전(빌드 산출물 신선도 포함)        P15 프로파일 상태·차단 조건(drive interlock)
 P16 민감 정보 분리                 P17 적용 설정 되읽기(노드 파라미터 = Effective Configuration)
"""
import fcntl
import glob
import os
import shutil
import subprocess
import time
from pathlib import Path

from . import config as C
from . import plans as PL
from . import rosgraph as G

RANK = {"OK": 0, "WARN": 1, "UNVERIFIED": 2, "BLOCK": 3}


def _r(code, title, status, level, detail=""):
    return {"code": code, "title": title, "status": status, "level": level, "detail": detail}


def overall(results):
    worst = "OK"
    for r in results:
        if RANK[r["status"]] > RANK[worst]:
            worst = r["status"]
    return worst


# ------------------------------------------------------------------------------------------- 도메인·포트 점유(호스트)

def dds_port_band(domain):
    """RTPS 기본 포트 규칙(PB 7400, DG 250): 도메인 d의 참가자들은 7400+250d ~ 7400+250d+249 대역의 UDP 포트를 쓴다."""
    base = 7400 + 250 * int(domain)
    return base, base + 249


def bound_udp_ports():
    """이 netns(호스트 기본)에서 바인딩된 UDP 포트 집합. /proc/net/udp{,6}를 읽는다(외부 도구 없음)."""
    ports = set()
    for f in ("/proc/net/udp", "/proc/net/udp6"):
        try:
            with open(f) as fh:
                lines = fh.read().splitlines()[1:]
            for line in lines:
                local = line.split()[1]
                ports.add(int(local.split(":")[1], 16))
        except OSError:
            pass
    return ports


def bound_tcp_ports():
    ports = set()
    for f in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            with open(f) as fh:
                lines = fh.read().splitlines()[1:]
            for line in lines:
                parts = line.split()
                if parts[3] == "0A":  # LISTEN
                    ports.add(int(parts[1].split(":")[1], 16))
        except OSError:
            pass
    return ports


def shm_segments_for_domain(domain):
    """Fast DDS 공유 메모리 세그먼트(/dev/shm/fastrtps_port<N>) 중 이 도메인 포트 대역에 속하는 것. netns로 분리되지 않는다."""
    lo, hi = dds_port_band(domain)
    hits = []
    for p in glob.glob("/dev/shm/fastrtps_port*"):
        tail = p.rsplit("port", 1)[-1].split("_")[0]
        if tail.isdigit() and lo <= int(tail) <= hi:
            hits.append(os.path.basename(p))
    return hits


def lock_dir():
    base = os.environ.get("XDG_RUNTIME_DIR") or f"/tmp/limoctl-{os.getuid()}"
    d = Path(base) / "limoctl" / "locks"
    d.mkdir(parents=True, exist_ok=True)
    return d


def lock_is_free(name):
    """잠금 파일을 잠깐 비차단으로 잡아 보고 곧바로 놓는다(현재 보유자가 있는지 확인만)."""
    p = lock_dir() / f"{name}.lock"
    fd = os.open(p, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.flock(fd, fcntl.LOCK_UN)
        return True
    except BlockingIOError:
        return False
    finally:
        os.close(fd)


def allocate_domains(eff, bundle, prof):
    """프로파일의 도메인 풀에서 잠기지 않은 도메인을 고른다. 반환: ({역할: id}, 오류 목록)."""
    pools = bundle["registry"].get("domain_pools", {})
    pool = pools.get(prof["domain_pool"])
    if not pool:
        return {}, [f"도메인 풀 {prof['domain_pool']!r}이 레지스트리에 없음"]
    ids = list(pool.get("ids") or [])
    mode = eff["contract"]["config"]["compute"]["mode"]
    need = ["edge", "central"] if (mode == "distributed" and prof["runner"] == "simulation") else ["single"]
    if prof["runner"] == "real_distributed":
        if not pool.get("central_ids"):
            return {"edge": ids[0] if ids else None}, ["real_distributed: Central 도메인이 레지스트리에 할당되지 않음(사용자 결정 필요)"]
        return {"edge": ids[0], "central": pool["central_ids"][0]}, []
    if prof["runner"] == "real_onboard":
        return {"single": ids[0]}, []
    free = [d for d in ids if lock_is_free(f"domain-{d}")]
    if len(free) < len(need):
        return {}, [f"도메인 풀 {prof['domain_pool']} {ids} 중 비어 있는 도메인 부족(필요 {len(need)}, 가능 {free}) — 다른 limoctl 실행이 사용 중"]
    return dict(zip(need, free)), []


# ------------------------------------------------------------------------------------------- 정적·호스트 점검

def static_and_host(profile, bundle, overlays=(), cli_set=None, host=None, peer=None, for_up=False, repo=C.REPO_ROOT, run_dir=None):
    """실행 전 점검. 반환: (report, eff 또는 None, plan 또는 None)."""
    res = []
    prof = (bundle["profiles"].get("profiles") or {}).get(profile)
    eff = plan = None
    if prof is None:
        res.append(_r("P01", "프로파일 존재", "BLOCK", "static", f"알 수 없는 프로파일 {profile!r}"))
        return _report(profile, "pre", res, None, None, host), None, None
    try:
        eff = C.build_effective(profile, bundle, overlays, cli_set, host, repo)
    except C.ConfigError as e:
        cats = {"P01": [], "P02": [], "P03": [], "P04": [], "P13": [], "P16": []}
        for msg in e.errors:
            if msg.startswith(("UNKNOWN_KEY", "MISSING_KEY", "FIXED_KEY")) or "schema" in msg:
                cats["P01"].append(msg)
            elif msg.startswith("TYPE_RANGE"):
                cats["P02"].append(msg)
            elif msg.startswith("SAFETY_FLOOR"):
                cats["P03"].append(msg)
            elif msg.startswith("COMPAT: ALGO") or "ALGO_LIMITS" in msg:
                cats["P13"].append(msg)
            elif "비밀" in msg:
                cats["P16"].append(msg)
            else:
                cats["P04"].append(msg)
        titles = {"P01": "스키마·필수 키·모르는 키·고정 키", "P02": "타입·단위·범위", "P03": "안전 floor", "P04": "설정 호환성",
                  "P13": "알고리즘 속도 한계 ⊆ Edge 안전 한계", "P16": "민감 정보 분리"}
        for code, msgs in cats.items():
            res.append(_r(code, titles[code], "BLOCK" if msgs else "UNVERIFIED", "static",
                          "; ".join(msgs) if msgs else "다른 설정 오류로 이 항목을 판정하지 못함"))
        res.append(_r("P15", "프로파일 상태", "BLOCK" if prof["status"] != "available" else "OK", "static",
                      _status_detail(prof)))
        return _report(profile, "pre", res, None, None, host), None, None
    # 설정이 유효하면 각 항목 OK와 근거
    res.append(_r("P01", "스키마·필수 키·모르는 키·고정 키", "OK", "static", f"limo.config/1, 키 {len(C.flatten(eff['contract']['config']))}개"))
    res.append(_r("P02", "타입·단위·범위", "OK", "static", "모든 키가 스키마 범위 안(NaN·0 이하 시간값 없음)"))
    res.append(_r("P03", "안전 floor", "OK", "static", f"느슨해진 값 없음, floor sha256 {bundle['floor_hash'][:16]}"))
    res.append(_r("P04", "설정 호환성", "WARN" if eff["warnings"] else "OK", "static", "; ".join(eff["warnings"]) or "센서·알고리즘·전송·안전 조합 정상"))
    algo_w = [w for w in eff["warnings"] if "ALGO_LIMITS" in w]
    res.append(_r("P13", "알고리즘 속도 한계 ⊆ Edge 안전 한계", "WARN" if algo_w else "OK", "static",
                  "; ".join(algo_w) or ("Nav2 비활성" if not eff["contract"]["config"]["algorithm"]["nav2"]["enabled"] else "Nav2 한계 ≤ Edge − 마진, 후진 없음")))
    res.append(_r("P16", "민감 정보 분리", "OK", "static", "공유 설정에 비밀 키 없음; 비밀은 host secrets.*_file 참조만"))
    # P05 도메인
    domains, derr = allocate_domains(eff, bundle, prof)
    res.append(_r("P05", "Domain ID·Namespace", "BLOCK" if derr else "OK", "host",
                  "; ".join(derr) or f"할당 {domains} (풀 {prof['domain_pool']}, 소유 {bundle['registry']['domain_pools'][prof['domain_pool']].get('owner')}); "
                  f"robot_id={eff['contract']['config']['robot']['robot_id']}(단일 로봇: 절대 토픽 이름)"))
    run_dir = run_dir or "/nonexistent/plan_only"
    plan = PL.build_plan(eff, host, domains or {"single": 0, "edge": 0, "central": 0}, run_dir)
    res += [_p06(eff, domains, prof, bundle, plan), _p07_static(eff, plan, prof), _p08(eff, plan), _p09(eff, domains, prof),
            _p10_static(eff, plan), _p11_static(plan, host), _p12(eff, host), _p14(repo, eff, plan, peer), _p15(prof, for_up, plan)]
    return _report(profile, "pre", res, eff, plan, host), eff, plan


def _status_detail(prof):
    if prof["status"] == "blocked":
        return "BLOCKED: " + " | ".join(prof.get("blocked_by") or [])
    if prof["status"] == "plan_only":
        return "plan_only: 이 노트북에서는 정적 계획·preflight만(실행은 해당 장비의 기존 supervisor로)"
    return "available"


def _p06(eff, domains, prof, bundle, plan=None):
    t = eff["contract"]["config"]["transport"]
    details, status = [], "OK"
    udp = bound_udp_ports()
    for role, d in (domains or {}).items():
        if d is None:
            continue
        lo, hi = dds_port_band(d)
        used = sorted(p for p in udp if lo <= p <= hi)
        shm = shm_segments_for_domain(d)
        if t["netns_isolation"]:
            # 실행은 자기 netns 안에서 UDP를 쓰므로 호스트 UDP 점유는 충돌이 아니다. 그러나 /dev/shm은 공유된다.
            if shm:
                status = "BLOCK" if t["fastdds_shm"] else max(status, "WARN", key=RANK.get)
                details.append(f"{role} 도메인 {d}: 호스트 /dev/shm에 같은 대역 SHM {len(shm)}개(다른 실행) — 이 실행은 SHM 끔(UDP 전용)이라 섞이지 않음")
            details.append(f"{role} 도메인 {d}: netns 격리(호스트 UDP {lo}~{hi} 점유 {len(used)}개는 다른 netns라 무관)")
        else:
            if used:
                status = "BLOCK"
                details.append(f"{role} 도메인 {d}: UDP {lo}~{hi} 대역에 바인딩 {len(used)}개(사용 중) — ephemeral 대역 겹침 포함")
            if shm:
                status = "BLOCK"
                details.append(f"{role} 도메인 {d}: 같은 대역 SHM {len(shm)}개")
            if not used and not shm:
                details.append(f"{role} 도메인 {d}: UDP {lo}~{hi}·SHM 비어 있음")
    forbidden = set(bundle["registry"].get("ports", {}).get("forbidden", []))
    details.append(f"TCP 포트: 이 계획은 TCP 포트를 열지 않음(금지 포트 {sorted(forbidden)} 미사용)")
    for part in sorted({s.get("env", {}).get("IGN_PARTITION") for s in (plan or {}).get("services", []) if s.get("env", {}).get("IGN_PARTITION")}):
        same, unreadable = processes_with_env("IGN_PARTITION", part)
        if same:
            status = "BLOCK"
            details.append(f"IGN_PARTITION {part}를 이미 쓰는 프로세스 {same}")
        else:
            details.append(f"IGN_PARTITION {part} 고유(다른 사용자 프로세스 {unreadable}개는 권한 없어 확인 불가)")
    return _r("P06", "포트·UDP 대역·SHM·IGN_PARTITION 점유", status, "host", "; ".join(details) or "도메인 없음")


def _p07_static(eff, plan, prof):
    mp = prof["motor_path"]
    probs, notes = [], []
    for s in plan["services"]:
        joined = " ".join(map(str, s.get("cmd", [])))
        real_hint = any(x in joined for x in ("limo_integrated_auto_mapping_real.launch.py", "limo_base", "usb_resolver", "/dev/tty"))
        if mp == "none" and (s.get("motor") == "real" or real_hint):
            probs.append(f"{s['name']}: motor_path=none인데 실제 구동 경로({s.get('motor')}) 포함")
        if "allow_motor_drive:=" in joined and "allow_motor_drive:=false" not in joined:
            probs.append(f"{s['name']}: allow_motor_drive가 'false'가 아님 — drive interlock 없이 구동 경로를 열 수 없다")
        if s.get("motor") == "virtual":
            notes.append(f"{s['name']}: 가상 구동 경로(Gazebo) — 허용 소비자 {plan.get('virtual_cmd_consumers')}")
    if eff["contract"]["derived"]["allow_motor_drive"] != "false":
        probs.append("derived.allow_motor_drive != 'false'")
    return _r("P07", "모터 경로(정적: 실제 드라이버·allow_motor_drive)", "BLOCK" if probs else "OK", "static",
              "; ".join(probs) or (f"motor_path={mp}; 실제 드라이버·장치 경로 없음" if mp == "none" else f"motor_path={mp}; allow_motor_drive:=false")
              + ("; " + "; ".join(notes) if notes else "") + " — 실행 중 그래프·장치 검사는 runtime 단계(P07R)")


def _p08(eff, plan):
    t = eff["contract"]["config"]["transport"]
    bad = []
    for s in plan["services"]:
        e = s.get("env", {})
        if e and e.get("RMW_IMPLEMENTATION") not in (None, t["rmw"]):
            bad.append(f"{s['name']}: RMW {e.get('RMW_IMPLEMENTATION')}")
        if e and "ROS_LOCALHOST_ONLY" in e and e["ROS_LOCALHOST_ONLY"] != ("1" if t["localhost_only"] else "0"):
            bad.append(f"{s['name']}: ROS_LOCALHOST_ONLY 불일치")
    parent = {k: os.environ.get(k) for k in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY") if os.environ.get(k)}
    note = f"서비스 환경은 계약에서 생성(부모 셸 값 {parent}는 상속하지 않고 덮어씀)" if parent else "서비스 환경은 계약에서 생성"
    return _r("P08", "실행 환경 변수", "BLOCK" if bad else "OK", "static", "; ".join(bad) or note)


def _p09(eff, domains, prof):
    rid = eff["contract"]["config"]["robot"]["robot_id"]
    if prof["runner"].startswith("real_"):
        return _r("P09", "중복 실행(로봇·도메인 잠금)", "UNVERIFIED", "host", "실차 프로파일: LIMO 쪽 supervisor가 단일 실행을 보장해야 함(이 호스트에서 확인 불가)")
    busy = [] if lock_is_free(f"robot-{rid}") else [f"robot-{rid}"]
    return _r("P09", "중복 실행(로봇·도메인 잠금)", "BLOCK" if busy else "OK", "host",
              f"잠금 보유 중: {busy} — 같은 로봇의 다른 limoctl 실행이 있음" if busy else f"robot-{rid}·도메인 {list((domains or {}).values())} 잠금 가능")


def _p10_static(eff, plan):
    mp = eff["contract"]["config"]["algorithm"]["map_publisher"]
    declared = plan.get("map_publisher")
    ok = (mp == "none" and declared in (None, "none")) or declared == mp or plan["runner"].startswith("real_") or plan["runner"] == "simulation"
    return _r("P10", "TF·/map 발행 권한(정적 선언)", "OK" if ok else "BLOCK", "static",
              f"TF 권한 {plan.get('tf_authority')}, /map 발행자 {declared} (설정 {mp}) — 실행 중 발행자 대조는 P10R")


def _p11_static(plan, host):
    missing = []
    for s in plan["services"]:
        if s.get("available") is False:
            continue
        for tok in s.get("cmd", []):
            for part in str(tok).split():
                if part.startswith("/") and ("/lib/" in part or part.endswith((".py", ".sh", "setup.bash"))) and not os.path.exists(part.strip("'\"")):
                    missing.append(f"{s['name']}: {part}")
    bag = (host or {}).get("paths", {}).get("replay_bag")
    if plan["runner"] == "replay_central" and not (bag and Path(os.path.expanduser(bag), "metadata.yaml").is_file()):
        missing.append(f"replay_bag 없음 또는 metadata.yaml 없음: {bag}")
    return _r("P11", "센서·필수 노드(정적: 실행 파일·입력 존재)", "BLOCK" if missing else "OK", "static",
              "; ".join(missing[:8]) or "계획의 실행 파일·스크립트·입력 존재 — 토픽 발행·주기는 P11R")


def _p12(eff, host):
    r = eff["contract"]["config"]["resource"]
    cores = os.cpu_count() or 0
    mem = None
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    mem = int(line.split()[1]) // 1024
    except OSError:
        pass
    root = os.path.expanduser((host or {}).get("paths", {}).get("run_root", "~/.local/state/limoctl/runs"))
    probe = root
    while not os.path.exists(probe):
        probe = os.path.dirname(probe)
    disk = shutil.disk_usage(probe).free // (1 << 20)
    gpu = shutil.which("nvidia-smi") is not None
    probs = []
    if cores < r["min_cpu_cores"]:
        probs.append(f"CPU {cores} < {r['min_cpu_cores']}")
    if mem is None:
        status_mem = "UNVERIFIED"
    elif mem < r["min_free_mem_mb"]:
        probs.append(f"가용 메모리 {mem} MB < {r['min_free_mem_mb']}")
    if disk < r["min_free_disk_mb"]:
        probs.append(f"디스크 여유 {disk} MB < {r['min_free_disk_mb']}")
    if r["gpu"] == "required" and not gpu:
        probs.append("GPU 필요하지만 nvidia-smi 없음")
    status = "BLOCK" if probs else ("UNVERIFIED" if mem is None else "OK")
    return _r("P12", "CPU·메모리·디스크·GPU", status, "host",
              "; ".join(probs) or f"CPU {cores}, 가용 메모리 {mem} MB, 디스크 여유 {disk} MB({probe}), GPU {'있음' if gpu else '없음'}")


def _git(repo, *args):
    try:
        return subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None


def source_version(repo=C.REPO_ROOT):
    """소스 버전: commit, dirty 여부, dirty digest(추적 파일 변경 내용 + 미추적 파일 목록의 해시)."""
    head = _git(repo, "rev-parse", "HEAD")
    diff = _git(repo, "diff", "HEAD")
    untracked = _git(repo, "ls-files", "--others", "--exclude-standard")
    if head is None:
        return {"git_commit": None, "dirty": None, "dirty_digest": None}
    dirty = bool((diff or "").strip() or (untracked or "").strip())
    return {"git_commit": head.strip(), "dirty": dirty,
            "dirty_digest": C.sha256_text((diff or "") + "\n--untracked--\n" + (untracked or "")) if dirty else None}


def _p14(repo, eff, plan, peer):
    iv = C.interface_versions(repo)
    probs, warns = [], []
    if iv["edge_contract_sources_missing"]:
        probs.append(f"계약 소스 없음: {iv['edge_contract_sources_missing']}")
    if iv["link_frame_version"] != "LLK4":
        warns.append(f"링크 프레임 버전 {iv['link_frame_version']}(기대 LLK4)")
    # 빌드 산출물 신선도: 실행할 Edge Gate 바이너리가 계약 소스보다 오래됐으면 다른 계약으로 시험하게 된다
    for s in plan["services"]:
        if s["name"] == "edge_command_gate" and s.get("available") is not False:
            exe = next((t for t in " ".join(map(str, s["cmd"])).split() if t.endswith("/edge_command_gate")), None)
            if exe and os.path.exists(exe):
                newest = max(os.path.getmtime(Path(repo) / r) for r in C.CONTRACT_SOURCES[:3])
                if os.path.getmtime(exe) < newest:
                    probs.append(f"edge_command_gate 바이너리가 계약 소스보다 오래됨 — 재빌드 필요({exe})")
    for s in plan["services"]:
        if s.get("delegate") == "run_dist_sim" and not (s.get("env") or {}).get("DIST_WS"):
            warns.append("위임 도구의 Edge 계약 사본(DIST_WS) 미고정 — 형제 worktree 자동 탐색이라 계약 버전이 이 계획과 다를 수 있음(host.paths.dist_ws 지정 권장)")
    if peer is not None:
        diffs = C.compare_contracts(eff, peer)
        if diffs:
            probs.append(f"Edge↔Central 공유 계약 불일치 {len(diffs)}건: " + "; ".join(diffs[:5]))
        else:
            warns.append(f"peer 계약 일치(contract_hash {eff['contract_hash'][:16]}, host_hash 차이는 허용)")
    sv = source_version(repo)
    detail = (f"edge_contract_source {str(iv['edge_contract_source_hash'])[:16]}, {iv['link_frame_version']}, "
              f"git {str(sv['git_commit'])[:12]} dirty={sv['dirty']}")
    status = "BLOCK" if probs else ("WARN" if [w for w in warns if not w.startswith("peer 계약 일치")] else "OK")
    return _r("P14", "소스·인터페이스 계약 버전" + (" + peer 비교" if peer is not None else ""), status,
              "peer" if peer is not None else "static", "; ".join(probs + warns + [detail]))


def _p15(prof, for_up, plan):
    if prof["status"] == "blocked":
        return _r("P15", "프로파일 상태·drive interlock", "BLOCK", "static", _status_detail(prof))
    unavailable = [f"{s['name']}: {s.get('reason')}" for s in plan["services"] if s.get("available") is False]
    if prof["status"] == "plan_only" or unavailable:
        return _r("P15", "프로파일 상태·drive interlock", "BLOCK" if for_up else "OK", "static",
                  (_status_detail(prof) + "; " if prof["status"] == "plan_only" else "") + "; ".join(unavailable))
    if prof["motor_path"] == "drive":
        return _r("P15", "프로파일 상태·drive interlock", "BLOCK", "static", "drive interlock 미구현 — 구동 경로를 열지 않는다")
    return _r("P15", "프로파일 상태·drive interlock", "OK", "static", f"available, motor_path={prof['motor_path']}(구동 없음)")


def _report(profile, phase, results, eff, plan, host):
    return {"profile": profile, "phase": phase, "role": (host or {}).get("role", "single_host"), "status": overall(results),
            "contract_hash": eff["contract_hash"] if eff else None, "host_hash": eff["host_hash"] if eff else None,
            "motor_path": eff["contract"]["derived"]["motor_path"] if eff else None, "results": results, "checked_at": time.time()}


def processes_with_env(name, value, exclude=()):
    """환경 변수 name=value를 가진 프로세스(이 사용자 것만 읽을 수 있다). 반환: (일치 PID 목록, 읽지 못한 프로세스 수)."""
    hit, unreadable = [], 0
    needle = f"{name}={value}".encode()
    for e in glob.glob("/proc/[0-9]*/environ"):
        pid = int(e.split("/")[2])
        if pid in exclude or pid == os.getpid():
            continue
        try:
            with open(e, "rb") as f:
                if needle in f.read().split(b"\0"):
                    hit.append(pid)
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            unreadable += 1
    return hit, unreadable


# ------------------------------------------------------------------------------------------- 실행 중 그래프 점검

def runtime(execf, plan, eff, run_pids, retries=3):
    """실행 직후 ROS 그래프 점검(P07R, P10R, P11R, P17). execf(argv, timeout) → (rc, text). run_pids: 이 실행의 PID 목록."""
    res = []
    mp = eff["contract"]["derived"]["motor_path"]
    # 목격자(witness) 확인: "실제 드라이버 노드가 안 보인다"는 결과는 조회가 이 실행의 노드를 실제로 보고 있을 때만 믿는다.
    # daemon 없는 조회는 discovery를 놓칠 수 있으므로, 계획에 있는 노드가 하나도 안 보이면 부재를 OK로 판정하지 않는다(UNVERIFIED).
    witness = set(plan.get("witness_nodes") or [])
    nodes = None
    for _ in range(retries):
        nodes = G.node_list(execf)
        if nodes and (not witness or witness & set(nodes)):
            break
        time.sleep(2)
    if nodes is None or (witness and not witness & set(nodes)):
        res.append(_r("P07R", "모터 경로(실행 중 그래프·장치)", "UNVERIFIED", "runtime_graph",
                      f"그래프 조회가 이 실행의 노드({sorted(witness)})를 보지 못함 — 부재를 확인할 수 없음; 본 노드 {nodes}"))
        return res
    probs = [f"실제 드라이버 노드 {n}" for n in nodes if n in PL.REAL_MOTOR_NODES]
    for t in PL.REAL_MOTOR_TOPICS:
        info = G.topic_info(execf, t)
        if info and (info["subscribers"] or info["publishers"]) and mp == "none":
            probs.append(f"{t}: pub {info['publishers']} sub {info['subscribers']}")
    # 가상 구동 경로의 토픽마다 허용 소비자 목록을 대조한다(프로파일별). 목록에 없는 토픽의 /cmd_vel은 "소비자 0"이 기대값이다.
    vc = dict(plan.get("virtual_cmd_consumers") or {})
    vc.setdefault("/cmd_vel", [])
    notes = []
    for topic, allowed in sorted(vc.items()):
        info = G.topic_info(execf, topic)
        if not info:
            notes.append(f"{topic} 없음")
            continue
        extra = [n for n in info["subscribers"] if n not in allowed]
        if extra and mp == "none":
            probs.append(f"{topic} 소비자 {extra}는 허용된 가상 구동 노드 {allowed}가 아님")
        notes.append(f"{topic} pub {info['publishers']} sub {info['subscribers']}(허용 {allowed})")
    cmd_note = "; ".join(notes)
    dev = serial_fds(run_pids)
    if dev:
        probs.append(f"이 실행의 프로세스가 직렬 장치를 열고 있음: {dev}")
    res.append(_r("P07R", "모터 경로(실행 중 그래프·장치)", "BLOCK" if probs else "OK", "runtime_graph",
                  "; ".join(probs) or f"실제 드라이버 노드·/limo_driver/cmd_vel 없음, 직렬 장치 fd 없음; {cmd_note}"))
    # P10R TF·/map
    tf = G.topic_info(execf, "/tf")
    mp_ = G.topic_info(execf, "/map")
    want_map = plan.get("map_publisher")
    tf_allowed = set((plan.get("tf_authority") or {}).values()) | {"robot_state_publisher", "ros_gz_bridge", "static_transform_publisher"}
    tprob = []
    if tf:
        extra = sorted(set(tf["publishers"]) - tf_allowed)
        if extra:
            tprob.append(f"/tf 허용 밖 발행자 {extra}")
    if want_map and want_map != "none":
        pubs = (mp_ or {}).get("publishers", [])
        if pubs and sorted(set(pubs)) != [want_map]:
            tprob.append(f"/map 발행자 {pubs} != [{want_map}]")
        if not pubs:
            res.append(_r("P10R", "TF·/map 발행 권한(실행 중)", "UNVERIFIED" if not tprob else "BLOCK", "runtime_graph",
                          "; ".join(tprob) or f"/map 발행자 아직 없음(기대 {want_map}) — 늦게 뜨는 노드일 수 있음"))
            tprob = None
    elif mp_ and mp_["publishers"]:
        tprob.append(f"/map 발행자가 없어야 하는데 {mp_['publishers']}")
    if tprob is not None:
        res.append(_r("P10R", "TF·/map 발행 권한(실행 중)", "BLOCK" if tprob else "OK", "runtime_graph",
                      "; ".join(tprob) or f"/tf 발행자 {sorted(set((tf or {}).get('publishers', [])))}, /map 발행자 {(mp_ or {}).get('publishers', [])}"))
    # P11R 센서·필수 노드: 서비스 ready 토픽에 발행자가 있는가
    missing = []
    for s in plan["services"]:
        for t in (s.get("ready") or {}).get("topics", []):
            info = None
            for _ in range(retries):  # discovery 지연으로 한 번 못 보는 것과 실제 부재를 구분
                info = G.topic_info(execf, t)
                if info and info["publishers"]:
                    break
                time.sleep(1)
            if not info or not info["publishers"]:
                missing.append(f"{s['name']}: {t} 발행자 없음({retries}회 조회)")
    res.append(_r("P11R", "센서·필수 노드(실행 중)", "BLOCK" if missing else "OK", "runtime_graph",
                  "; ".join(missing) or "모든 준비 토픽에 발행자 있음(주기 측정은 하지 않음)"))
    # P17 적용 설정 되읽기
    for s in plan["services"]:
        if s["name"] == "edge_command_gate" and "params" in s:
            text = G.param_dump(execf, "/edge_command_gate")
            if text is None:
                res.append(_r("P17", "적용 설정 되읽기(edge_command_gate)", "UNVERIFIED", "runtime_graph", "param dump 실패"))
                continue
            import yaml
            got = (yaml.safe_load(text) or {}).get("/edge_command_gate", {}).get("ros__parameters", {})
            bad = []
            for k, v in s["params"].items():
                g = got.get(k)
                if isinstance(v, list):
                    g = list(g or [])
                if isinstance(v, float) and isinstance(g, (int, float)):
                    same = abs(float(g) - v) < 1e-12
                else:
                    same = g == v
                if not same:
                    bad.append(f"{k}: 기대 {v!r} 실제 {g!r}")
            res.append(_r("P17", "적용 설정 되읽기(edge_command_gate)", "BLOCK" if bad else "OK", "runtime_graph",
                          "; ".join(bad) or f"노드 파라미터 {len(s['params'])}개 = Effective Configuration"))
    return res


def serial_fds(pids):
    """주어진 PID들이 연 파일 중 실제 직렬 장치(모터·LiDAR 등) — 이름으로 판단하지 않고 열린 fd로 본다."""
    hits = []
    for pid in pids:
        for fd in glob.glob(f"/proc/{pid}/fd/*"):
            try:
                target = os.readlink(fd)
            except OSError:
                continue
            if target.startswith(PL.SERIAL_DEVICE_PREFIXES):
                hits.append(f"pid {pid}: {target}")
    return hits
