"""공통 실행 계약의 설정 스키마(limo.config/1) — 키·타입·단위·범위·열거값을 한 곳에 선언한다.

## 왜 코드로 선언하나
JSON Schema 같은 외부 검증 라이브러리를 새로 들이지 않기 위해(설치·의존성 추가 없이) 표준 라이브러리만으로 검사할 수 있는
평평한 표(점으로 이은 키 → 규칙)로 둔다. 설정 파일의 모든 잎(leaf) 키는 이 표에 있어야 한다 — **표에 없는 키는 오타로 보고 거부**한다
(조용히 무시되는 설정이 가장 위험하다).

## 단위 규칙
단위는 키 이름 끝에 붙인다(`_m`, `_m_s`, `_rad_s`, `_ms`, `_hz`, `_mb`). 값은 숫자여야 한다. `"0.2 s"` 같은 문자열은 타입 오류로 거부되어
"단위를 값에 섞어 쓴" 실수를 잡는다. 정수 단위(ms, mb)는 정수만, 실수 단위는 int/float 모두 허용하되 NaN·Inf는 거부한다.
"""
import math
import re

SCHEMA_VERSION = 1

# 규칙 필드: type(str|int|float|bool|list|topic), unit, min, max, enum, items(list 원소 타입), allow_empty
_T = re.compile(r"^/[A-Za-z0-9_/]*$")  # ROS 절대 토픽 이름(단일 로봇 프로파일은 기존 절대 이름 유지)

SCHEMA = {
    "schema_version": {"type": "int", "enum": [1]},
    # Robot: 장비·구동 방식·기구학
    "robot.robot_id": {"type": "str", "pattern": r"^[a-z][a-z0-9_]{0,31}$"},
    "robot.model": {"type": "str", "enum": ["limo_pro"]},
    "robot.drive_mode": {"type": "str", "enum": ["diff", "ackermann"]},
    "robot.wheelbase_m": {"type": "float", "unit": "m", "min": 0.05, "max": 1.0},
    "robot.track_m": {"type": "float", "unit": "m", "min": 0.05, "max": 1.0},
    "robot.base_frame": {"type": "str", "enum": ["base_footprint", "base_link"]},
    # Compute: 실행 위치
    "compute.mode": {"type": "str", "enum": ["single_host", "onboard", "distributed"]},
    # Sensor
    **{f"sensor.{s}.enabled": {"type": "bool"} for s in ("lidar", "imu", "wheel_odom", "depth", "rgb")},
    "sensor.lidar.topic": {"type": "topic"},
    "sensor.imu.topic": {"type": "topic"},
    "sensor.wheel_odom.topic": {"type": "topic"},
    "sensor.lidar.rate_hz": {"type": "float", "unit": "Hz", "min": 1.0, "max": 30.0},
    "sensor.imu.rate_hz": {"type": "float", "unit": "Hz", "min": 10.0, "max": 400.0},
    "sensor.wheel_odom.rate_hz": {"type": "float", "unit": "Hz", "min": 5.0, "max": 200.0},
    "sensor.depth.rate_hz": {"type": "float", "unit": "Hz", "min": 1.0, "max": 30.0},
    "sensor.rgb.rate_hz": {"type": "float", "unit": "Hz", "min": 1.0, "max": 30.0},
    # Transport
    "transport.rmw": {"type": "str", "enum": ["rmw_fastrtps_cpp", "rmw_cyclonedds_cpp", "rmw_zenoh_cpp"]},
    "transport.localhost_only": {"type": "bool"},
    "transport.netns_isolation": {"type": "bool"},
    "transport.fastdds_shm": {"type": "bool"},
    "transport.boundary": {"type": "str", "enum": ["none", "ros_bridge_mock", "zenoh"]},
    "transport.tailscale": {"type": "bool"},
    # Algorithm
    "algorithm.odometry": {"type": "str", "enum": ["b0", "f1b", "f3b", "f4", "f5_improved"]},
    "algorithm.slam": {"type": "str", "enum": ["slam_toolbox", "none"]},
    "algorithm.map_publisher": {"type": "str", "enum": ["slam_toolbox", "amcl", "none"]},
    "algorithm.nav2.enabled": {"type": "bool"},
    "algorithm.nav2.params_file": {"type": "str"},
    "algorithm.nav2.velocity_override.max_vx_m_s": {"type": "float", "unit": "m/s", "min": 0.0, "max": 1.0},
    "algorithm.nav2.velocity_override.min_vx_m_s": {"type": "float", "unit": "m/s", "min": -1.0, "max": 1.0},
    "algorithm.nav2.velocity_override.max_wz_rad_s": {"type": "float", "unit": "rad/s", "min": 0.0, "max": 3.0},
    "algorithm.frontier.enabled": {"type": "bool"},
    # Media
    "media.depth_codec": {"type": "str", "enum": ["none", "rvl", "png", "zstd"]},
    "media.rgb_codec": {"type": "str", "enum": ["none", "jpeg", "h264"]},
    # Resource
    "resource.min_cpu_cores": {"type": "int", "min": 1, "max": 256},
    "resource.min_free_mem_mb": {"type": "int", "unit": "MB", "min": 0, "max": 1_000_000},
    "resource.min_free_disk_mb": {"type": "int", "unit": "MB", "min": 0, "max": 10_000_000},
    "resource.gpu": {"type": "str", "enum": ["none", "optional", "required"]},
    # Safety (방향 규칙은 safety_floor.yaml)
    "safety.edge_gate.max_vx_m_s": {"type": "float", "unit": "m/s", "min": 0.0, "max": 1.0},
    "safety.edge_gate.min_vx_m_s": {"type": "float", "unit": "m/s", "min": -1.0, "max": 1.0},
    "safety.edge_gate.max_wz_rad_s": {"type": "float", "unit": "rad/s", "min": 0.0, "max": 3.0},
    # 시간 값은 0 이하가 의미 없고(0 = 즉시 만료/무한 해석 위험) 상한은 floor가 정한다 — min 1로 0·음수를 거부(codex-02 부정 시험 권고)
    **{f"safety.edge_gate.{k}": {"type": "int", "unit": "ms", "min": 1, "max": 600_000} for k in (
        "cmd_timeout_ms", "max_ttl_ms", "max_cmd_age_ms", "latch_after_ms", "arm_idle_timeout_ms", "pending_timeout_ms",
        "max_approval_ms", "required_input_timeout_ms")},
    "safety.approval_issuer": {"type": "int", "min": 0, "max": 2**63 - 1},
    # Gazebo 가상 구동의 명령 시간 제한(실차 STM32 명령 타임아웃에 해당하는 층). 0 = 제한 없음이라 허용하지 않는다(min 1).
    "safety.sim_drive_timeout_ms": {"type": "int", "unit": "ms", "min": 1, "max": 1000},
    "safety.watchdog_in_loop": {"type": "bool"},
    "safety.watchdog_status_topic": {"type": "str"},
    "safety.velocity_margin.vx_m_s": {"type": "float", "unit": "m/s", "min": 0.0, "max": 0.5},
    "safety.velocity_margin.wz_rad_s": {"type": "float", "unit": "rad/s", "min": 0.0, "max": 1.0},
    # Recording / Diagnostics — 블랙박스·성능 분석의 확장 지점(이번에는 메타데이터와 기존 기록 도구 연결만)
    "recording.enabled": {"type": "bool"},
    "recording.topics": {"type": "list", "items": "topic", "allow_empty": True},
    "recording.max_bag_mb": {"type": "int", "unit": "MB", "min": 1, "max": 100_000},
    "recording.system_logs": {"type": "bool"},
    "diagnostics.publish_run_config": {"type": "bool"},
    "diagnostics.edge_status_topic": {"type": "topic"},
    "diagnostics.heartbeat_topic": {"type": "topic"},
}

REQUIRED = sorted(SCHEMA)  # 이번 판은 모든 키가 필수다(기본값 파일이 전부 채운다). 누락 = 기본값 파일 손상 또는 잘못된 병합

# 공유 설정에 들어가면 안 되는 이름(비밀 값). 비밀은 host.yaml의 secrets.*_file(경로)로만 참조한다.
SECRET_KEY = re.compile(r"(token|password|passwd|secret|api_key|private_key|credential)", re.I)


def check_value(key, value, rule):
    """값 하나를 규칙으로 검사한다. 문제 문자열 목록을 돌려준다(빈 목록 = 통과)."""
    t = rule["type"]
    errs = []
    if t == "bool":
        if not isinstance(value, bool):
            errs.append(f"{key}: bool이어야 함(현재 {type(value).__name__})")
        return errs
    if t == "int":
        if isinstance(value, bool) or not isinstance(value, int):
            errs.append(f"{key}: 정수여야 함 — 단위 {rule.get('unit', '-')}는 키 이름이 나타낸다(현재 {value!r})")
            return errs
    elif t == "float":
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            errs.append(f"{key}: 숫자여야 함 — 단위 {rule.get('unit', '-')}는 키 이름이 나타낸다(현재 {value!r})")
            return errs
        if not math.isfinite(float(value)):
            errs.append(f"{key}: NaN·Inf 불가")
            return errs
    elif t in ("str", "topic"):
        if not isinstance(value, str):
            errs.append(f"{key}: 문자열이어야 함(현재 {type(value).__name__})")
            return errs
        if t == "topic" and not _T.match(value):
            errs.append(f"{key}: ROS 절대 토픽 이름이어야 함(현재 {value!r})")
        if "pattern" in rule and not re.match(rule["pattern"], value):
            errs.append(f"{key}: 형식 {rule['pattern']} 불일치(현재 {value!r})")
    elif t == "list":
        if not isinstance(value, list):
            return [f"{key}: 목록이어야 함"]
        if not value and not rule.get("allow_empty"):
            errs.append(f"{key}: 빈 목록 불가")
        for i, v in enumerate(value):
            errs += check_value(f"{key}[{i}]", v, {"type": rule["items"]})
        return errs
    if "enum" in rule and value not in rule["enum"]:
        errs.append(f"{key}: 허용 값 {rule['enum']} 아님(현재 {value!r})")
    if "min" in rule and isinstance(value, (int, float)) and value < rule["min"]:
        errs.append(f"{key}: 최솟값 {rule['min']} 미만(현재 {value})")
    if "max" in rule and isinstance(value, (int, float)) and value > rule["max"]:
        errs.append(f"{key}: 최댓값 {rule['max']} 초과(현재 {value})")
    return errs
