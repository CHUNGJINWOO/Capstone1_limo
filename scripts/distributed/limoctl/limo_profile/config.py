"""설정 로딩·병합·검증·Effective Configuration·해시.

## 데이터 흐름
  defaults.yaml ─┐
  profiles.yaml(profile_defaults) ─┤ 병합(뒤가 앞을 덮음, 키마다 출처 기록)
  --overlay 파일(사이트·시험) ─────┤
  --set key=value(CLI) ────────────┘
        → fixed 키 재적용(덮으려 했으면 오류) → 스키마 검사(타입·단위·범위·모르는 키·누락) → 안전 floor 방향 검사
        → 호환성 검사 → Effective Configuration(공유 계약) + host 블록(호스트 로컬) → contract_hash / host_hash

## 두 종류의 해시 (Edge·Central 비교의 핵심)
- **contract_hash**: 두 호스트가 반드시 같아야 하는 것 — 프로파일·공유 설정·안전 floor·참조 파일 *내용*·Edge 계약 소스·인터페이스 버전.
  경로는 넣지 않고 내용 해시만 넣는다 → 체크아웃 위치가 달라도 같다.
- **host_hash**: 호스트마다 달라도 되는 것 — 로컬 경로·장치·호스트 이름·ROS 배포판. 비교하지 않고 기록만 한다.
실행마다 정해지는 값(run_id, 도메인 할당, IGN_PARTITION)은 둘 다에 넣지 않고 실행 메타데이터에만 둔다.

## 우선순위 요약
비안전 키: CLI > overlay > profile_defaults > defaults. 프로파일 fixed 키: 누구도 못 바꿈. 안전 키: 위 순서로 정해지되 floor보다 느슨하면 거부.
환경 변수는 병합하지 않는다(실행 환경이 계약과 다르면 preflight P08이 막는다).
"""
import copy
import hashlib
import json
import os
import re
import socket
from pathlib import Path

import yaml

from . import schema as S

HERE = Path(__file__).resolve().parent
CONFIG_DIR = HERE.parent / "config"
REPO_ROOT = HERE.parents[3]  # scripts/distributed/limoctl/limo_profile → 저장소 루트


class ConfigError(Exception):
    """검증 실패 목록을 담는다. 하나라도 있으면 실행 불가(fail-closed)."""

    def __init__(self, errors):
        super().__init__("; ".join(errors))
        self.errors = errors


def load_yaml(path):
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return data if data is not None else {}


def flatten(d, prefix=""):
    """중첩 딕셔너리 → {'a.b.c': 값}. 목록은 잎(leaf)으로 둔다."""
    out = {}
    for k, v in d.items():
        key = f"{prefix}.{k}" if prefix else str(k)
        if isinstance(v, dict) and v:
            out.update(flatten(v, key))
        else:
            out[key] = v
    return out


def unflatten(flat):
    out = {}
    for key in sorted(flat):
        cur = out
        parts = key.split(".")
        for p in parts[:-1]:
            cur = cur.setdefault(p, {})
        cur[parts[-1]] = flat[key]
    return out


def canonical(obj):
    """재현 가능한 직렬화: 키 정렬·공백 없음·UTF-8. 실수는 Python repr(왕복 가능한 최단 표현)로 고정된다."""
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def sha256_text(s):
    return hashlib.sha256(s.encode("utf-8")).hexdigest()


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_set(items):
    """--set key=value 목록 → 평평한 딕셔너리. 값은 YAML로 해석(숫자·불리언·목록)."""
    out = {}
    for it in items or []:
        if "=" not in it:
            raise ConfigError([f"--set 형식은 key=value: {it!r}"])
        k, v = it.split("=", 1)
        out[k.strip()] = yaml.safe_load(v)
    return out


# ------------------------------------------------------------------------------------------- 인터페이스·계약 소스 버전

# Edge 안전 계약의 원본 파일(이 파일들의 내용이 같아야 Edge·Central·시험이 같은 계약을 쓴다는 근거가 된다)
CONTRACT_SOURCES = [
    "capstone_ws/src/limo_dist_edge/include/limo_dist_edge/edge_gate_core.hpp",
    "capstone_ws/src/limo_dist_edge/src/edge_gate_core.cpp",
    "capstone_ws/src/limo_dist_edge/src/edge_command_gate_node.cpp",
    "capstone_ws/src/limo_dist_msgs/msg/CmdEnvelope.msg",
    "capstone_ws/src/limo_dist_msgs/msg/EdgeHeartbeat.msg",
    "capstone_ws/src/limo_dist_msgs/srv/OpenSession.srv",
    "capstone_ws/src/limo_dist_msgs/srv/ApproveDrive.srv",
    "rust/crates/limo_link/src/frame.rs",
]


def interface_versions(repo=REPO_ROOT):
    """계약 소스 해시와 링크 프레임 버전(LLKn). 파일이 없으면 None(→ preflight P14가 UNVERIFIED/BLOCK)."""
    parts, missing = [], []
    for rel in CONTRACT_SOURCES:
        p = Path(repo) / rel
        if p.is_file():
            parts.append(f"{rel}:{sha256_file(p)}")
        else:
            missing.append(rel)
    llk = None
    frame = Path(repo) / "rust/crates/limo_link/src/frame.rs"
    if frame.is_file():
        m = re.search(r'const MAGIC: &\[u8; 4\] = b"(LLK\d+)";', frame.read_text(encoding="utf-8"))
        llk = m.group(1) if m else None
    return {
        "edge_contract_source_hash": sha256_text("\n".join(parts)) if not missing else None,
        "edge_contract_sources_missing": missing,
        "link_frame_version": llk,
        "config_schema": f"limo.config/{S.SCHEMA_VERSION}",
    }


# ------------------------------------------------------------------------------------------- 병합·검증

def load_bundle(config_dir=CONFIG_DIR):
    d = Path(config_dir)
    return {
        "defaults": load_yaml(d / "defaults.yaml"),
        "profiles": load_yaml(d / "profiles.yaml"),
        "floor": load_yaml(d / "safety_floor.yaml"),
        "registry": load_yaml(d / "registry.yaml"),
        "floor_hash": sha256_file(d / "safety_floor.yaml"),
        "config_dir": str(d),
    }


def _secret_scan(flat, where):
    return [f"{where}: 공유 설정에 비밀로 보이는 키 {k!r} — 비밀은 host.yaml secrets.*_file(경로)로만" for k in flat if S.SECRET_KEY.search(k)]


def merge(profile_name, bundle, overlays=(), cli_set=None):
    """층을 병합하고 (평평한 값, 출처, 오류 목록)을 돌려준다. 오류가 있어도 가능한 데까지 병합해 보고를 돕는다."""
    errors = []
    profiles = bundle["profiles"].get("profiles", {})
    if bundle["profiles"].get("schema") != "limo.profile/1":
        errors.append("profiles.yaml: schema limo.profile/1 아님")
    if profile_name not in profiles:
        raise ConfigError([f"알 수 없는 프로파일 {profile_name!r}. 사용 가능: {sorted(profiles)}"])
    prof = profiles[profile_name]
    layers = [("defaults", flatten(bundle["defaults"])), ("profile_defaults", dict(prof.get("profile_defaults") or {}))]
    for i, ov in enumerate(overlays):
        data = ov if isinstance(ov, dict) else load_yaml(ov)
        layers.append((f"overlay[{i}]:{Path(str(ov)).name if not isinstance(ov, dict) else 'inline'}", flatten(data)))
    if cli_set:
        layers.append(("cli_set", dict(cli_set)))
    flat, prov = {}, {}
    for name, layer in layers:
        if name != "defaults":
            errors += _secret_scan(layer, name)
        for k, v in layer.items():
            flat[k], prov[k] = v, name
    # 프로파일 고정 키: 어떤 층이 다른 값을 넣었으면 오류(조용히 되돌리지 않는다 — 사용자가 무엇이 무시됐는지 알아야 한다)
    for k, v in (prof.get("fixed") or {}).items():
        if k in flat and flat[k] != v and prov.get(k) not in ("defaults", "profile_defaults"):
            errors.append(f"FIXED_KEY: {k}는 프로파일 {profile_name}에서 {v!r}로 고정 — {prov[k]}의 {flat[k]!r}는 허용되지 않음")
        flat[k], prov[k] = v, "profile_fixed"
    return flat, prov, errors, prof


def validate_schema(flat):
    errors = []
    for k, v in flat.items():
        rule = S.SCHEMA.get(k)
        if rule is None:
            near = [s for s in S.SCHEMA if s.split(".")[-1] == k.split(".")[-1]]
            errors.append(f"UNKNOWN_KEY: {k}" + (f" (비슷한 키: {near[0]})" if near else ""))
            continue
        errors += [f"TYPE_RANGE: {e}" for e in S.check_value(k, v, rule)]
    for k in S.REQUIRED:
        if k not in flat:
            errors.append(f"MISSING_KEY: {k}")
    return errors


def check_floor(flat, prov, floor):
    """안전 floor 방향 규칙. 느슨해진 값은 출처와 함께 거부한다."""
    errors = []
    if floor.get("schema") != "limo.safety_floor/1":
        return ["SAFETY_FLOOR: schema limo.safety_floor/1 아님"]
    for key, rule in (floor.get("rules") or {}).items():
        if key not in flat:
            errors.append(f"SAFETY_FLOOR: {key} 누락")
            continue
        v, f, d = flat[key], rule["value"], rule["direction"]
        if not isinstance(v, (int, float)) or isinstance(v, bool):
            continue  # 타입 오류는 스키마 검사가 보고
        bad = (d == "max" and v > f) or (d == "min" and v < f) or (d == "true_only" and v is not True)
        if bad:
            errors.append(f"SAFETY_FLOOR: {key}={v} ({prov.get(key)})는 floor {f}({d})보다 느슨함 — 안전 설정은 더 엄격하게만 바꿀 수 있다")
    return errors


def check_compat(flat, prof, bundle, repo=REPO_ROOT):
    """설정 간 호환성(정적). (오류, 경고) 목록."""
    errors, warns = [], []
    mp = prof["motor_path"]
    g = lambda k: flat.get(k)  # noqa: E731
    # 센서 ↔ 알고리즘
    if g("algorithm.odometry") in ("f5_improved", "f1b") and not g("sensor.imu.enabled"):
        errors.append(f"COMPAT: algorithm.odometry={g('algorithm.odometry')}는 IMU가 필요(sensor.imu.enabled=false)")
    if g("algorithm.odometry") in ("b0", "f1b", "f3b") and not g("sensor.wheel_odom.enabled"):
        errors.append(f"COMPAT: algorithm.odometry={g('algorithm.odometry')}는 wheel odometry가 필요")
    if g("algorithm.odometry") in ("f4", "f5_improved", "f3b") and not g("sensor.lidar.enabled"):
        errors.append(f"COMPAT: algorithm.odometry={g('algorithm.odometry')}(ICP)는 LiDAR가 필요")
    if g("algorithm.slam") == "slam_toolbox" and not g("sensor.lidar.enabled"):
        errors.append("COMPAT: slam_toolbox는 LiDAR가 필요")
    if g("algorithm.frontier.enabled") and not (g("algorithm.nav2.enabled") and g("algorithm.slam") != "none"):
        errors.append("COMPAT: frontier는 nav2와 SLAM이 필요")
    # /map 발행 권한은 정확히 하나
    if g("algorithm.slam") == "slam_toolbox" and g("algorithm.map_publisher") not in ("slam_toolbox",):
        errors.append("COMPAT: slam_toolbox 실행 시 /map·map→odom 발행자는 slam_toolbox여야 함(amcl 동시 발행 금지)")
    if g("algorithm.slam") == "none" and g("algorithm.map_publisher") == "slam_toolbox":
        errors.append("COMPAT: SLAM 없이 map_publisher=slam_toolbox 불가")
    # 미디어 ↔ 센서
    if g("media.depth_codec") != "none" and not g("sensor.depth.enabled"):
        errors.append("COMPAT: depth 코덱은 depth 센서가 필요")
    if g("media.rgb_codec") != "none" and not g("sensor.rgb.enabled"):
        errors.append("COMPAT: RGB 코덱은 RGB 센서가 필요")
    # 전송 ↔ 계산 위치
    if g("transport.boundary") == "zenoh" and g("compute.mode") != "distributed":
        errors.append("COMPAT: zenoh 경계는 distributed에서만")
    if g("transport.rmw") == "rmw_zenoh_cpp":
        errors.append("COMPAT: rmw_zenoh_cpp는 비교 시험 전용(단절 복구 1.1~4.9 s 측정) — 실행 프로파일 미지원(R-9 결정 전)")
    if g("transport.netns_isolation") and g("transport.fastdds_shm") and g("transport.rmw") == "rmw_fastrtps_cpp":
        errors.append("COMPAT: netns 격리에서 Fast DDS SHM은 /dev/shm을 공유해 격리를 깬다 — fastdds_shm=false 필요")
    if g("transport.tailscale") and prof["motor_path"] == "none":
        warns.append("COMPAT: mock·replay·simulation에서 tailscale=true는 의미 없음(실제 네트워크를 쓰지 않는다)")
    # 안전 ↔ 프로파일
    if mp in ("locked", "drive") and not g("safety.watchdog_in_loop"):
        errors.append("COMPAT: 실차 프로파일은 safety.watchdog_in_loop=true 필수(Watchdog 정지 → 승인 소멸 규칙)")
    if g("safety.watchdog_in_loop") and not g("safety.watchdog_status_topic"):
        errors.append("COMPAT: watchdog_in_loop=true인데 watchdog_status_topic이 비어 있음")
    if mp == "drive" and not g("safety.approval_issuer"):
        errors.append("COMPAT: drive 프로파일은 safety.approval_issuer가 필요(0이면 아무도 승인 못 함)")
    issuers = set((bundle.get("registry") or {}).get("issuers", {}).values())
    if g("safety.approval_issuer") and g("safety.approval_issuer") not in issuers:
        errors.append(f"COMPAT: safety.approval_issuer {g('safety.approval_issuer')}는 레지스트리 issuers에 없음(승인 출처는 한 소스에서 관리)")
    if g("robot.drive_mode") != "diff":
        errors.append("COMPAT: robot.drive_mode는 diff만(DECISIONS 2026-11-24). 다른 구동 방식은 사용자 결정 필요")
    # 알고리즘 속도 한계 ⊆ Edge 안전 한계 − 마진 (CP-G09)
    errors_v, warns_v = check_velocity_limits(flat, prof, repo)
    errors += errors_v
    warns += warns_v
    return errors, warns


def nav2_velocity_limits(params_file, override):
    """Nav2 velocity_smoother의 실제 적용 한계: 프로파일 override가 있으면 그것(claude-02 방식: 공유 YAML 무수정, 실행 폴더 병합본)."""
    data = load_yaml(params_file)
    vs = (data.get("velocity_smoother") or {}).get("ros__parameters") or {}
    mx, mn = vs.get("max_velocity"), vs.get("min_velocity")
    base = {"max_vx_m_s": mx[0] if mx else None, "min_vx_m_s": mn[0] if mn else None, "max_wz_rad_s": mx[2] if mx else None}
    eff = dict(base)
    eff.update({k: v for k, v in (override or {}).items() if v is not None})
    return base, eff


def check_velocity_limits(flat, prof, repo=REPO_ROOT):
    errors, warns = [], []
    if not flat.get("algorithm.nav2.enabled"):
        return errors, warns
    p = Path(repo) / flat["algorithm.nav2.params_file"]
    if not p.is_file():
        return [f"COMPAT: nav2 params_file 없음: {flat['algorithm.nav2.params_file']}"], warns
    ov = {k.split(".")[-1]: flat[k] for k in flat if k.startswith("algorithm.nav2.velocity_override.")}
    _, eff = nav2_velocity_limits(p, ov)
    gate = {k: flat[f"safety.edge_gate.{k}"] for k in ("max_vx_m_s", "min_vx_m_s", "max_wz_rad_s")}
    m_vx, m_wz = flat["safety.velocity_margin.vx_m_s"], flat["safety.velocity_margin.wz_rad_s"]
    probs = []
    if eff["max_vx_m_s"] is None or eff["max_vx_m_s"] > gate["max_vx_m_s"] - m_vx + 1e-12:
        probs.append(f"Nav2 max_vx {eff['max_vx_m_s']} > Edge {gate['max_vx_m_s']} − 마진 {m_vx}")
    if eff["min_vx_m_s"] is None or eff["min_vx_m_s"] < gate["min_vx_m_s"] - 1e-12:
        probs.append(f"Nav2 min_vx {eff['min_vx_m_s']} < Edge min_vx {gate['min_vx_m_s']}(후진 금지)")
    if eff["max_wz_rad_s"] is None or eff["max_wz_rad_s"] > gate["max_wz_rad_s"] - m_wz + 1e-12:
        probs.append(f"Nav2 max_wz {eff['max_wz_rad_s']} > Edge {gate['max_wz_rad_s']} − 마진 {m_wz}")
    if probs:
        msg = "ALGO_LIMITS(CP-G09): " + "; ".join(probs)
        # Edge Gate가 경로에 있는 프로파일(분산·mock·시뮬 분산)에서는 거부 → 정지 → 탐색 중단이 되므로 BLOCK. 온보드는 기존 Safety Gate가
        # 후진을 0으로 클램프하므로 동작은 같지만(D-01) 설정 불일치를 경고한다.
        (errors if flat.get("compute.mode") == "distributed" or prof["runner"] == "mock_edge" else warns).append(msg)
    return errors, warns


def build_effective(profile_name, bundle, overlays=(), cli_set=None, host=None, repo=REPO_ROOT):
    """Effective Configuration과 해시를 만든다. 검증 오류가 있으면 ConfigError."""
    flat, prov, errors, prof = merge(profile_name, bundle, overlays, cli_set)
    errors += validate_schema(flat)
    errors += check_floor(flat, prov, bundle["floor"])
    if not errors:
        ce, cw = check_compat(flat, prof, bundle, repo)
        errors += ce
    else:
        cw = []
    if errors:
        raise ConfigError(errors)
    shared = unflatten(flat)
    referenced = {}
    if flat.get("algorithm.nav2.enabled"):
        referenced["algorithm.nav2.params_file"] = sha256_file(Path(repo) / flat["algorithm.nav2.params_file"])
    iface = interface_versions(repo)
    derived = {
        "motor_path": prof["motor_path"],
        "clock": prof["clock"],
        "status": prof["status"],
        # 실차 launch의 문자열 규칙: 정확히 'true'일 때만 구동 토픽. locked·none은 항상 'false'. drive도 여기서는 'false'로 두고
        # drive interlock(별도 단계)이 통과할 때만 실행 계획이 'true'로 바꾼다 — 프로파일 선택만으로는 구동 경로가 열리지 않는다.
        "allow_motor_drive": "false",
        "blocked_by": list(prof.get("blocked_by") or []),
    }
    contract = {
        "schema_version": S.SCHEMA_VERSION,
        "profile": profile_name,
        "derived": derived,
        "config": shared,
        "safety_floor_hash": bundle["floor_hash"],
        "referenced_file_hashes": referenced,
        "interfaces": {k: iface[k] for k in ("edge_contract_source_hash", "link_frame_version", "config_schema")},
    }
    host_block = host_section(host)
    eff = {
        "contract": contract,
        "contract_hash": sha256_text(canonical(contract)),
        "host": host_block,
        "host_hash": sha256_text(canonical(host_block)),
        "provenance": dict(sorted(prov.items())),
        "warnings": cw,
    }
    return eff


def host_section(host):
    """호스트 로컬 블록: 경로·장치·역할·호스트 이름. 비밀은 값이 아니라 '참조 존재 여부'만 남긴다."""
    host = copy.deepcopy(host or {})
    secrets = host.pop("secrets", {}) or {}
    return {
        "schema": host.get("schema", "limo.host/1"),
        "role": host.get("role", "single_host"),
        "paths": host.get("paths", {}),
        "devices": host.get("devices", {}),
        "secret_refs": {k: ("present" if os.path.isfile(os.path.expanduser(str(v))) else "missing") for k, v in secrets.items()},
        "hostname": socket.gethostname(),
        "ros_distro": os.environ.get("ROS_DISTRO"),
    }


def load_host(path):
    """호스트 설정 로드 + 검증(공유 설정 키를 여기 넣는 것을 막는다: 여기는 경로·장치·비밀 참조만)."""
    if not path:
        return {}
    data = load_yaml(os.path.expanduser(path))
    errs = []
    if data.get("schema") != "limo.host/1":
        errs.append("host.yaml: schema limo.host/1 아님")
    allowed = {"schema", "role", "paths", "devices", "secrets"}
    errs += [f"host.yaml: 허용되지 않은 키 {k!r}(공유 설정은 overlay로)" for k in data if k not in allowed]
    if data.get("role", "single_host") not in ("single_host", "edge", "central"):
        errs.append("host.yaml: role은 single_host|edge|central")
    for k, v in (data.get("secrets") or {}).items():
        if not k.endswith("_file"):
            errs.append(f"host.yaml secrets.{k}: 비밀은 *_file(경로)로만 참조")
        if not isinstance(v, str):
            errs.append(f"host.yaml secrets.{k}: 경로 문자열이어야 함")
    if errs:
        raise ConfigError(errs)
    return data


def compare_contracts(a, b):
    """두 Effective Configuration(Edge·Central)의 공유 계약 비교. 다르면 차이 키 목록(→ BLOCK). host 차이는 무시."""
    if a["contract_hash"] == b["contract_hash"]:
        return []
    fa, fb = flatten(a["contract"]), flatten(b["contract"])
    keys = sorted(set(fa) | set(fb))
    return [f"{k}: {fa.get(k)!r} != {fb.get(k)!r}" for k in keys if fa.get(k) != fb.get(k)]
