#!/usr/bin/env python3
"""분산 아키텍처 정적 구조 검사 — 소스를 읽기만 한다(빌드·실행·네트워크·ROS 노드 기동 없음).

## 무엇을 검사하나 (Phase D)
  C1  계층 간 순환 의존성·계층 역전: Rust 크레이트(Cargo.toml)와 ROS 2 패키지(package.xml)의 의존 그래프.
  C2  인터페이스 호환성: CmdEnvelope.msg ↔ C++ Envelope 구조체 ↔ Rust Envelope 구조체의 필드 이름·순서·정수 폭,
      Edge 상태 코드(C++ enum ↔ Rust frame::edge_state ↔ FFI State).
  C3  중복·불일치 설정값: 같은 의미의 상수(토큰 나이·TTL·링크 상실 시간)가 C++ 코어와 Rust 모의에서 같은지.
  C4  큐·버퍼 상한: Rust의 unbounded 채널, 상한 없는 Vec 누적(통계 포함), C++ ROS 노드의 QoS depth.
  C5  명령·TF 발행 권한: /cmd_vel 계열 발행 코드와 TF 브로드캐스터를 모아 허용 목록과 대조.

## 판정 방식
  각 검사는 PASS / FAIL / INFO를 낸다. FAIL = 설계 원칙 위반(순환, 상한 없는 큐 …), INFO = 알려진 차이 보고.
  허용 목록(ALLOW_*)은 이 파일 위쪽에 모아 두었고, **허용 목록 변경은 설계 변경이므로 리뷰 대상**이다.

## 한계
  정규식 기반 휴리스틱이다: 동적으로 만들어지는 토픽 이름, 매크로, 다른 파일로 위임된 발행은 놓칠 수 있다.
  "발견되지 않음"은 "없음"의 증명이 아니다. launch 파일 조합 시 런타임 충돌은 실제 실행으로만 확인된다.

사용: check_architecture.py <저장소 루트> <출력 JSON 경로(새 파일)>
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
OUT = Path(sys.argv[2])
if OUT.exists():
    sys.exit(f"{OUT} 이미 존재 — 새 경로를 쓰세요 (기존 결과 덮어쓰기 금지)")

results = []  # (id, status, 제목, 상세 목록)


def add(cid, status, title, detail):
    results.append({"id": cid, "status": status, "title": title, "detail": detail})


# ---------------------------------------------------------------------------------------------- C1 의존 그래프
# 계층 번호: 작을수록 낮은(하위, 일반적) 계층. 의존은 같은 번호 이하로만 향해야 한다(dev-dependency는 제외).
RUST_LAYER = {"limo_wire": 0, "rvl_sys": 0, "edge_gate_sys": 0, "limo_session": 1, "limo_netmon": 1, "limo_link": 2}
ROS_LAYER = {"limo_dist_msgs": 0, "limo_depth_codec": 0, "limo_dist_edge": 1}


def find_cycle(graph):
    """DFS로 순환 하나를 찾는다. 없으면 None."""
    color, stack = {}, []

    def dfs(n):
        color[n] = 1
        stack.append(n)
        for m in graph.get(n, ()):
            if color.get(m, 0) == 1:
                return stack[stack.index(m):] + [m]
            if color.get(m, 0) == 0:
                c = dfs(m)
                if c:
                    return c
        stack.pop()
        color[n] = 2
        return None

    for n in list(graph):
        if color.get(n, 0) == 0:
            c = dfs(n)
            if c:
                return c
    return None


def rust_graph():
    g, dev = {}, {}
    for toml in sorted((ROOT / "rust/crates").glob("*/Cargo.toml")):
        name = toml.parent.name
        text = toml.read_text()
        sections = re.split(r"^\[(.+?)\]\s*$", text, flags=re.M)  # [헤더, 본문, 헤더, 본문 …]
        g[name], dev[name] = set(), set()
        for i in range(1, len(sections), 2):
            head, body = sections[i], sections[i + 1]
            if head in ("dependencies", "build-dependencies", "dev-dependencies"):
                for m in re.finditer(r"^(\w+)\s*=\s*\{[^}]*path\s*=", body, flags=re.M):
                    (dev if head == "dev-dependencies" else g)[name].add(m.group(1))
    return g, dev


def ros_graph():
    g = {}
    for xml in sorted((ROOT / "capstone_ws/src").glob("*/package.xml")):
        name = xml.parent.name
        deps = set(re.findall(r"<(?:depend|build_depend|exec_depend|build_export_depend)>([\w_]+)</", xml.read_text()))
        g[name] = deps
    names = set(g)
    return {n: {d for d in ds if d in names and d != n} for n, ds in g.items()}


def check_deps():
    rg, rdev = rust_graph()
    cyc = find_cycle(rg)
    inv = [f"{a} (계층 {RUST_LAYER[a]}) → {b} (계층 {RUST_LAYER[b]})" for a, ds in rg.items() for b in ds
           if a in RUST_LAYER and b in RUST_LAYER and RUST_LAYER[b] > RUST_LAYER[a]]
    unknown = [n for n in rg if n not in RUST_LAYER]
    add("C1.rust", "FAIL" if (cyc or inv or unknown) else "PASS", "Rust 크레이트 의존: 순환·계층 역전 없음",
        {"graph": {k: sorted(v) for k, v in rg.items()}, "dev_only": {k: sorted(v) for k, v in rdev.items() if v},
         "cycle": cyc, "layer_inversions": inv, "layer_unassigned": unknown})
    sg = ros_graph()
    # 분산 신규 패키지만 계층 규칙 적용(기존 limo_capstone 등은 순환 여부만).
    cyc = find_cycle(sg)
    inv = [f"{a} → {b}" for a, ds in sg.items() for b in ds
           if a in ROS_LAYER and b in ROS_LAYER and ROS_LAYER[b] > ROS_LAYER[a]]
    # 신규 분산 패키지가 기존 온보드 패키지(limo_capstone)에 의존하면 "독립 실행" 원칙 위반
    legacy_dep = [f"{a} → limo_capstone" for a in ROS_LAYER if "limo_capstone" in sg.get(a, ())]
    add("C1.ros", "FAIL" if (cyc or inv or legacy_dep) else "PASS",
        "ROS 2 패키지 의존: 순환·계층 역전 없음, 분산 패키지가 온보드 limo_capstone에 의존하지 않음",
        {"dist_packages": {k: sorted(sg.get(k, [])) for k in ROS_LAYER}, "cycle": cyc, "layer_inversions": inv,
         "dist_to_onboard": legacy_dep})


# ---------------------------------------------------------------------------------------------- C2 인터페이스 호환
def parse_msg_fields():
    f = []
    for line in (ROOT / "capstone_ws/src/limo_dist_msgs/msg/CmdEnvelope.msg").read_text().splitlines():
        line = line.split("#")[0].strip()
        m = re.match(r"^(\S+)\s+(\w+)$", line)
        if m and not m.group(1).startswith("uint8") or (m and m.group(2) in ("source",)):
            f.append((m.group(1), m.group(2)))
    return f


def check_interfaces():
    msg = parse_msg_fields()
    msg_names = [n for t, n in msg]
    core = (ROOT / "capstone_ws/src/limo_dist_edge/include/limo_dist_edge/edge_gate_core.hpp").read_text()
    cpp = re.search(r"struct Envelope\s*\{(.*?)\n\};", core, flags=re.S).group(1)  # 필드 초기화 `{0};`와 구분하려고 줄 시작의 `};`를 끝으로 본다
    cpp_fields = re.findall(r"(uint\d+_t|Twist6)\s+(\w+)\{", cpp)
    sess = (ROOT / "rust/crates/limo_session/src/lib.rs").read_text()
    rs = re.search(r"pub struct Envelope\s*\{(.*?)\}", sess, flags=re.S).group(1)
    rs_fields = re.findall(r"pub (\w+):\s*(\w+)", rs)
    # 판정에 쓰는 6개 필드(issued_at·source는 진단·출처용이라 Rust·C++ 값 타입에 없는 것이 설계)
    must = ["session_id", "generation", "seq", "echo_token", "nonce", "ttl_ms"]
    width = {"uint64": "u64", "uint32": "u32", "uint64_t": "u64", "uint32_t": "u32"}
    probs = []
    cpp_map = {n: width.get(t, t) for t, n in cpp_fields}
    rs_map = dict((n, t) for n, t in rs_fields)
    msg_map = {n: width.get(t, t) for t, n in msg}
    for n in must:
        if not (msg_map.get(n) == cpp_map.get(n) == rs_map.get(n)):
            probs.append(f"{n}: msg={msg_map.get(n)} cpp={cpp_map.get(n)} rust={rs_map.get(n)}")
    order_ok = [n for n in msg_names if n in must] == must == [n for _, n in cpp_fields if n in must] == [
        n for n, _ in rs_fields if n in must]
    if not order_ok:
        probs.append("필드 순서가 msg/C++/Rust에서 다름")
    add("C2.envelope", "FAIL" if probs else "PASS", "CmdEnvelope 판정 필드: msg ↔ C++ ↔ Rust 이름·폭·순서 일치",
        {"must_match": must, "problems": probs, "twist": "msg=geometry_msgs/Twist, C++=Twist6(6축), Rust=vx,wz(차동 구동 2축) — 의도된 축약"})
    # 상태 코드
    enum = re.search(r"enum class State\s*:\s*uint8_t\s*\{(.*?)\};", core, flags=re.S).group(1)
    cpp_states = {n: int(v) for n, v in re.findall(r"(\w+)\s*=\s*(\d+)", enum)}
    frame = (ROOT / "rust/crates/limo_link/src/frame.rs").read_text()
    rust_states = {n: int(v) for n, v in re.findall(r"pub const (\w+): u8 = (\d+);", re.search(r"pub mod edge_state\s*\{(.*?)\}", frame, flags=re.S).group(1))}
    sys_src = (ROOT / "rust/crates/edge_gate_sys/src/lib.rs").read_text()
    ffi_states = {n: int(v) for n, v in re.findall(r"(\w+)\s*=\s*(\d+),", re.search(r"pub enum State\s*\{(.*?)\}", sys_src, flags=re.S).group(1))}
    camel = lambda s: "".join(w.capitalize() for w in s.split("_"))
    bad = []
    for n, v in cpp_states.items():
        if rust_states.get(n) != v:
            bad.append(f"frame::edge_state::{n}={rust_states.get(n)} (C++ {v})")
        if ffi_states.get(camel(n)) != v:
            bad.append(f"edge_gate_sys::State::{camel(n)}={ffi_states.get(camel(n))} (C++ {v})")
    # ROS 메시지의 상태 상수(CP-G03)와 정지 원인 상수도 C++ 코어와 같은 값이어야 한다.
    hbmsg = (ROOT / "capstone_ws/src/limo_dist_msgs/msg/EdgeHeartbeat.msg").read_text()
    msg_states = {n: int(v) for n, v in re.findall(r"uint8 STATE_(\w+)=(\d+)", hbmsg)}
    for n, v in cpp_states.items():
        if msg_states.get(n) != v:
            bad.append(f"EdgeHeartbeat.msg STATE_{n}={msg_states.get(n)} (C++ {v})")
    cause_cpp = {n: int(v) for n, v in re.findall(r"(NONE|COMMS|SAFETY)\s*=\s*(\d+)", re.search(r"enum class StopCause.*?\};", core, flags=re.S).group(0))}
    cause_msg = {n: int(v) for n, v in re.findall(r"uint8 CAUSE_(\w+)=(\d+)", hbmsg)}
    cause_rs = {n: int(v) for n, v in re.findall(r"pub const (\w+): u8 = (\d+);", re.search(r"pub mod stop_cause\s*\{(.*?)\}", frame, flags=re.S).group(1))}
    if not (cause_cpp == cause_msg == cause_rs):
        bad.append(f"StopCause 불일치 cpp={cause_cpp} msg={cause_msg} rust={cause_rs}")
    add("C2.state_codes", "FAIL" if bad else "PASS", "Edge 상태·정지 원인 코드: C++ enum = ROS msg 상수 = Rust frame = FFI State",
        {"cpp": cpp_states, "cause": cause_cpp, "problems": bad})


# ---------------------------------------------------------------------------------------------- C3 중복·불일치 설정
def check_config_dupes():
    core = (ROOT / "capstone_ws/src/limo_dist_edge/include/limo_dist_edge/edge_gate_core.hpp").read_text()
    mock = (ROOT / "rust/crates/limo_link/src/edge_mock.rs").read_text()

    def cpp_ns(name):
        m = re.search(name + r"\{([\d']+)\}", core)
        return int(m.group(1).replace("'", "")) / 1e6 if m else None  # ns → ms

    def rs_ms(pat):
        m = re.search(pat, mock)
        return float(m.group(1)) * (1000 if "from_secs" in pat else 1) if m else None

    rows = [
        {"meaning": "명령 유효기간 상한 [ms]", "cpp": min(cpp_ns("cmd_timeout_ns"), cpp_ns("max_ttl_ns")),
         "rust_mock": rs_ms(r"max_ttl:\s*Duration::from_millis\((\d+)\)"), "note": "C++는 min(ttl, 250 ms)로 잘라 수락, 모의는 상한 초과를 거부"},
        {"meaning": "토큰 나이 상한 [ms]", "cpp": cpp_ns("max_cmd_age_ns"),
         "rust_mock": rs_ms(r"max_token_age:\s*Duration::from_millis\((\d+)\)"), "note": "모의가 더 엄격"},
        {"meaning": "링크 상실 래치 시간 [ms]", "cpp": cpp_ns("latch_after_ns"),
         "rust_mock": rs_ms(r"link_lost:\s*Duration::from_secs\((\d+)\)"), "note": "값은 같으나 동작이 다름(코어는 래치 후 로컬 reset 필요)"},
    ]
    diff = [r for r in rows if r["cpp"] != r["rust_mock"]]
    add("C3.mock_vs_core_constants", "INFO", "모의 판정기 상수 vs C++ 코어 기본값(중복 설정 현황)",
        {"rows": rows, "different": [r["meaning"] for r in diff],
         "action": "실제 규칙 시험은 CoreBackend(FFI)를 쓴다. 모의는 레거시 재현용이며 차이는 tests/gate_conformance.rs가 목록으로 고정"})
    # Central 쪽 상수와 C++ 명령 나이 상한의 관계: Central은 token 300 ms 넘으면 명령을 만들지 않아야 코어 상한(400)과 어긋나지 않는다.
    sess = (ROOT / "rust/crates/limo_session/src/lib.rs").read_text()
    m = re.search(r"max_token_age[^=]*=\s*Duration::from_millis\((\d+)\)", sess) or re.search(r"from_millis\((\d+)\)", sess)
    add("C3.central_token_age", "INFO", "Central 토큰 최대 나이 vs 코어 상한", {"central_ms_first_match": m.group(1) if m else None,
        "core_ms": cpp_ns("max_cmd_age_ns"), "rule": "Central 상한 < 코어 상한이어야 Central이 먼저 스스로 거른다(이중 방어)"})


# ---------------------------------------------------------------------------------------------- C4 큐·버퍼 상한
def check_bounds():
    findings, unbounded = [], []
    for rs in sorted((ROOT / "rust/crates").glob("*/src/**/*.rs")):
        t = rs.read_text()
        rel = str(rs.relative_to(ROOT))
        for m in re.finditer(r"unbounded_channel|mpsc::unbounded|crossbeam.*unbounded", t):
            unbounded.append(f"{rel}: {m.group(0)}")
        for m in re.finditer(r"(watch|mpsc|broadcast)::channel(?:::<[^>]*>)?\(([^)]*)\)", t):
            findings.append(f"{rel}: {m.group(1)}::channel({m.group(2).strip()[:40]})")
        # 상한 없는 누적: struct 필드가 Vec<f64>이고 push_capped를 거치지 않는 .push
        if "limo_link/src/lib.rs" in rel:
            raw_push = [ln.strip() for ln in t.splitlines() if re.search(r"st\.\w+\.push\(", ln)]
            findings.append(f"{rel}: 통계 Vec에 직접 push {len(raw_push)}곳 {raw_push[:3]}")
            if raw_push:
                unbounded.extend(f"{rel}: {ln}" for ln in raw_push if "approval_revocations" not in ln)
    # C++ 노드: 구독·발행 QoS depth
    node = (ROOT / "capstone_ws/src/limo_dist_edge/src/edge_command_gate_node.cpp").read_text()
    qos = re.findall(r"KeepLast\((\d+)\)|SensorDataQoS|rclcpp::QoS\((\d+)\)", node)
    add("C4.bounded", "FAIL" if unbounded else "PASS", "Rust 큐·통계가 상한을 가짐(unbounded 채널·무제한 push 없음)",
        {"channels": findings, "unbounded": unbounded, "cpp_edge_node_qos_depths": [a or b or "SensorData" for a, b in qos],
         "note": "approval_revocations(승인 철회 기록)는 사건당 1건이라 상한 대신 사건 수에 비례(철회는 승인 상태 전이 때만)"})


# ---------------------------------------------------------------------------------------------- C5 명령·TF 발행 권한
# 허용 목록: 이 노드/스크립트만 해당 토픽의 writer가 될 수 있다. 목록 변경 = 설계 변경(리뷰).
ALLOW_CMD_WRITERS = {
    "/cmd_vel": ["capstone_ws/src/limo_capstone/limo_capstone/stall_detector_node.py"],  # D-01: 단일 최종 게이트
}
# 벤더 튜토리얼/데모 패키지는 통합 런치에 포함되지 않는다는 전제(런치 파일에서 include 여부를 아래에서 확인)
DEMO_PACKAGES = ["limo_ros2_application"]


def check_writers():
    pubs = {}
    pat = re.compile(r"create_publisher\(\s*[\w.:<>]*\s*,\s*['\"](/?(?:cmd_vel\w*|fleet/nav_cmd_vel|limo_driver/cmd_vel))['\"]")
    for p in sorted((ROOT / "capstone_ws/src").rglob("*.py")):
        if "/test" in str(p) or "ament" in str(p):
            continue
        for m in pat.finditer(p.read_text(errors="ignore")):
            pubs.setdefault("/" + m.group(1).lstrip("/"), []).append(str(p.relative_to(ROOT)))
    unexpected, demo = {}, {}
    for topic, files in pubs.items():
        allowed = ALLOW_CMD_WRITERS.get(topic, [])
        for f in files:
            if f in allowed:
                continue
            (demo if any(f"/{d}/" in f for d in DEMO_PACKAGES) or "/scripts/isolated" in f else unexpected).setdefault(topic, []).append(f)
    # 데모 패키지가 통합 런치에 들어가는지
    includes = []
    for launch in (ROOT / "capstone_ws/src/limo_capstone/launch").glob("*.py"):
        if any(d in launch.read_text() for d in DEMO_PACKAGES):
            includes.append(str(launch.relative_to(ROOT)))
    add("C5.cmd_writers", "FAIL" if (unexpected or includes) else "PASS",
        "/cmd_vel 계열 writer가 허용 목록(단일 게이트) 밖에 없고 데모 패키지가 통합 런치에 포함되지 않음",
        {"allowed": ALLOW_CMD_WRITERS, "all_found": pubs, "unexpected": unexpected, "demo_or_test_writers": demo,
         "launch_files_including_demo_packages": includes,
         "note": "Edge Command Gate의 출력 토픽(/fleet/nav_cmd_vel)은 C++ 노드가 파라미터로 발행(소스에 문자열 상수가 없음)해 이 정규식에 잡히지 않는다 → 아래 정보 항목 참조"})
    # TF: 동적 TF 브로드캐스터는 odom_tf_relay_node 하나여야 한다(map→odom은 slam_toolbox/amcl — 외부 노드)
    dyn = [str(p.relative_to(ROOT)) for p in (ROOT / "capstone_ws/src").rglob("*.py")
           if "TransformBroadcaster(" in p.read_text(errors="ignore") and "StaticTransformBroadcaster(" not in p.read_text(errors="ignore")
           and "/test" not in str(p) and "magic_enum" not in str(p)]
    allowed_tf = ["capstone_ws/src/limo_capstone/limo_capstone/odom_tf_relay_node.py"]
    extra = [d for d in dyn if d not in allowed_tf and "limo_ros2_application" not in d]
    add("C5.tf_writers", "FAIL" if extra else "PASS", "동적 TF 브로드캐스터 코드는 odom_tf_relay_node 하나(+벤더 데모 제외)",
        {"found": dyn, "unexpected": extra,
         "tf_authority_table": {"map→odom": "slam_toolbox 또는 amcl(외부 노드, 둘 동시 금지)", "odom→base_footprint": "odom_tf_relay_node 단독",
                                "base_footprint→센서 링크": "정적 TF(limo_description/launch static_transform_publisher)"}})
    # 정적 TF 중복 child 프레임(launch 한 파일 안)
    dup = {}
    for launch in sorted((ROOT / "capstone_ws/src/limo_capstone/launch").glob("*.py")):
        t = launch.read_text()
        children = []
        for blk in re.finditer(r"static_transform_publisher.*?\n\s*\)", t, flags=re.S):
            strs = re.findall(r"['\"]([A-Za-z_][\w/]*)['\"]", blk.group(0))
            strs = [s for s in strs if s not in ("static_transform_publisher", "tf2_ros", "screen", "both", "log", "use_sim_time") and not s.startswith("--")]
            if len(strs) >= 2:
                children.append(strs[-1])
        d = {c for c in children if children.count(c) > 1}
        if d:
            dup[str(launch.relative_to(ROOT))] = sorted(d)
    add("C5.static_tf_dupes", "FAIL" if dup else "PASS", "한 launch 안에서 같은 child 프레임을 정적 TF로 중복 선언하지 않음(휴리스틱)", {"duplicates": dup})
    edge_param = re.search(r'declare_parameter<std::string>\("output_topic",\s*"([^"]+)"',
                           (ROOT / "capstone_ws/src/limo_dist_edge/src/edge_command_gate_node.cpp").read_text())
    add("C5.edge_gate_output", "INFO", "Edge Command Gate 출력 토픽(단일 writer 검사 대상)",
        {"output_topic_default": edge_param.group(1) if edge_param else None,
         "rule": "코어 노드는 자기 출력 토픽의 publisher 수가 1을 넘으면 FAULT_LATCHED. /cmd_vel_raw·/limo_driver/cmd_vel 직접 쓰기는 기존 Safety Gate·경계 allowlist 몫"})


def check_watchdog_allowlist():
    """R-13: 기존 launch의 Motion Watchdog writer 허용 목록에 edge_command_gate가 들어 있는가(정보). 없으면 분산 프로파일 통합 전에 소유자가
    launch(또는 프로파일 launch)에 반영해야 한다 — 이 저장소의 launch 파일은 다른 에이전트 소유라 수정하지 않았다."""
    launch = (ROOT / "capstone_ws/src/limo_capstone/launch/limo_integrated_auto_mapping_real.launch.py").read_text()
    m = re.search(r"'input_publisher_nodes':\s*\[([^\]]*)\]", launch)
    names = re.findall(r"'([\w]+)'", m.group(1)) if m else []
    add("C5.watchdog_allowlist", "INFO", "기존 launch의 Motion Watchdog nav writer 허용 목록(edge_command_gate 포함 여부)",
        {"allowlist": names, "contains_edge_command_gate": "edge_command_gate" in names,
         "action": "분산 프로파일은 목록에 edge_command_gate를 넣은 Watchdog 파라미터가 필요(격리 시험은 launch 소스와 나머지 파라미터가 같음을 확인하고 이 한 항목만 바꿔 실행). launch 변경은 소유자 결정."})


def check_single_authority():
    """주행 권한을 판정하는 Edge Gate 인스턴스는 하나여야 한다.
    (a) Rust FFI 코어(`edge_gate_sys`/`CoreBackend`)는 시험·연동 준비용이다: 기본 기능에서 꺼져 있고, limo_link의 선택 기능과 dev-dependency로만
        참조되며, 운영 실행 파일(src/bin)과 라이브러리 본문(lib.rs)이 직접 쓰지 않는다.
    (b) ROS 노드는 같은 로봇의 두 번째 Gate를 감지하면 둘 다 래치한다(heartbeat writer 수·출력 토픽 writer 수).
    (a)(b)는 코드 존재 검사다. 두 Gate가 실제로 래치되는지는 격리 ROS 시험(edge_chain_contract C12)이 확인한다."""
    problems = []
    toml = (ROOT / "rust/crates/limo_link/Cargo.toml").read_text()
    if re.search(r"^default\s*=.*real_core", toml, flags=re.M):
        problems.append("limo_link 기본 기능에 real_core가 켜져 있다")
    if 'edge_gate_sys = { path = "../edge_gate_sys", optional = true }' not in toml:
        problems.append("edge_gate_sys가 limo_link의 optional 의존성이 아니다")
    users = [d.parent.name for d in (ROOT / "rust/crates").glob("*/Cargo.toml") if "edge_gate_sys" in d.read_text() and d.parent.name not in ("edge_gate_sys", "limo_link")]
    if users:
        problems.append(f"limo_link 외 크레이트가 edge_gate_sys를 참조: {users}")
    prod = [str(p.relative_to(ROOT)) for p in list((ROOT / "rust/crates/limo_link/src/bin").glob("*.rs")) + [ROOT / "rust/crates/limo_link/src/lib.rs"]
            if "CoreBackend" in p.read_text() or "edge_gate_sys" in p.read_text()]
    # lib.rs 문서 주석에서 언급하는 것은 허용하되 코드(use/실사용)는 금지: 주석 줄(//!, ///, //)을 제외하고 검사
    prod_code = []
    for f in prod:
        code = [ln for ln in (ROOT / f).read_text().splitlines() if not ln.strip().startswith("//")]
        if any("CoreBackend" in ln or "edge_gate_sys" in ln for ln in code):
            prod_code.append(f)
    if prod_code:
        problems.append(f"운영 코드가 FFI 코어를 직접 사용: {prod_code}")
    node = (ROOT / "capstone_ws/src/limo_dist_edge/src/edge_command_gate_node.cpp").read_text()
    for needle in ("DUPLICATE_EDGE_GATE", "FOREIGN_WRITER_ON_OUTPUT"):
        if needle not in node:
            problems.append(f"노드에 {needle} 감지가 없다")
    add("C6.single_gate_authority", "FAIL" if problems else "PASS", "주행 권한 판정 Gate는 하나: FFI 코어는 시험 전용이고 ROS 노드가 중복 Gate를 감지해 래치",
        {"problems": problems, "ffi_users": ["limo_link(optional feature, dev-dependency)"], "runtime_check": "tests: edge_chain_contract C12"})


def main():
    check_deps()
    check_interfaces()
    check_config_dupes()
    check_bounds()
    check_writers()
    check_watchdog_allowlist()
    check_single_authority()
    OUT.write_text(json.dumps(results, ensure_ascii=False, indent=1) + "\n")
    worst = 0
    for r in results:
        print(f"{r['status']:5s} {r['id']:28s} {r['title']}")
        worst |= r["status"] == "FAIL"
    print("ARCH_CHECK", "FAIL" if worst else "PASS")
    sys.exit(1 if worst else 0)


if __name__ == "__main__":
    main()
