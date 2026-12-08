"""프로파일 → 실행 계획(서비스 목록).

## 원칙
- **새 실행 프레임워크를 만들지 않는다.** 서비스 항목은 기존 로봇 supervisor(`limo_robot_agent/supervisor.py`)의 설정 형식
  (`name, cmd, env, after, ready{after_s, topics}`)과 같은 모양으로 만든다 → 실차 프로파일의 계획은 그대로 LIMO의 supervisor 설정으로
  넘길 수 있고, 같은 `check_config()`로 정적 검증한다(supervisor 코드는 수정하지 않고 import만).
- 실행하는 명령은 모두 **기존** launch·노드·스크립트다(edge_command_gate, F4·relay·slam_toolbox, sim_diff launch, claude-02 run_dist_sim.sh).
- Effective Configuration의 안전 값은 노드 파라미터로 **명시적으로** 넘긴다(노드 기본값에 기대지 않음). 실행 뒤 preflight가 되읽어 대조한다.

## 서비스 항목 필드(supervisor 형식 + 확장)
  name, role(single|edge|central), cmd(list), env, after, ready{after_s, topics},
  available(False면 이 호스트에서 실행 불가 사유 reason), motor(real|virtual|none: 모터 경로 성격 — preflight P07),
  stop_rank(작을수록 먼저 멈춤: Central → Edge → 안전 계층 순으로 정지)
"""
import os
import shlex
from pathlib import Path

from .config import REPO_ROOT

UDP_ONLY_XML = "scripts/distributed/transport/fastdds_udp_only.xml"
ROS_SETUP = "/opt/ros/humble/setup.bash"

# P07: "실제 모터에 닿는 것"의 식별자. 노드 이름·실행 파일·장치로 판단한다(이름만 믿지 않고 장치 fd도 본다 — preflight 참조).
REAL_MOTOR_NODES = ("limo_base_node", "limo_base", "limo_driver")
REAL_MOTOR_TOPICS = ("/limo_driver/cmd_vel",)
SERIAL_DEVICE_PREFIXES = ("/dev/ttyUSB", "/dev/ttyACM", "/dev/ttyTHS", "/dev/ttylimo", "/dev/ydlidar", "/dev/ttyS")


def _ros_env(eff, domain, run_dir, host):
    c = eff["contract"]["config"]
    t = c["transport"]
    env = {
        "ROS_DOMAIN_ID": str(domain),
        "ROS_LOCALHOST_ONLY": "1" if t["localhost_only"] else "0",
        "RMW_IMPLEMENTATION": t["rmw"],
        "PYTHONNOUSERSITE": "1",            # ~/.local numpy 2.x가 시스템 cv_bridge와 충돌(승인 A5)
        "ROS2CLI_NO_DAEMON": "1",           # ros2 daemon을 띄우지 않는다(다른 실행과 공유되는 상태 회피)
        "ROS_LOG_DIR": str(Path(run_dir) / "roslog"),
        "LIMO_RUN_ID": Path(run_dir).name,  # 소유권 표식: 이 실행이 만든 모든 프로세스가 물려받는다(누수 검사 기준)
        "LIMO_PROFILE": eff["contract"]["profile"],
        "LIMO_CONTRACT_HASH": eff["contract_hash"],
    }
    if t["rmw"] == "rmw_fastrtps_cpp" and not t["fastdds_shm"]:
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(REPO_ROOT / UDP_ONLY_XML)
    return env


def _bash(setups, argv):
    """ROS setup을 source한 뒤 exec로 대상 명령을 실행(셸이 남지 않아 신호가 대상에 직접 간다)."""
    q = " ".join(_q(a) for a in argv)
    src = "; ".join(f"source {_q(s)}" for s in setups)
    return ["bash", "-c", f"set +u; {src}; exec {q}"]


def _q(s):
    return shlex.quote(str(s))


def edge_gate_params(eff):
    """Effective Configuration → edge_command_gate 노드 파라미터(이름은 노드 소스의 declare_parameter와 같다)."""
    c = eff["contract"]["config"]
    g = c["safety"]["edge_gate"]
    s = c["sensor"]
    req, types = [], []
    if s["lidar"]["enabled"]:
        req.append(s["lidar"]["topic"]); types.append("sensor_msgs/msg/LaserScan")
    if s["wheel_odom"]["enabled"]:
        req.append(s["wheel_odom"]["topic"]); types.append("nav_msgs/msg/Odometry")
    p = {
        "max_vx": float(g["max_vx_m_s"]), "min_vx": float(g["min_vx_m_s"]), "max_wz": float(g["max_wz_rad_s"]),
        "cmd_timeout_ms": g["cmd_timeout_ms"], "max_ttl_ms": g["max_ttl_ms"], "max_cmd_age_ms": g["max_cmd_age_ms"],
        "latch_after_ms": g["latch_after_ms"], "arm_idle_timeout_ms": g["arm_idle_timeout_ms"],
        "pending_timeout_ms": g["pending_timeout_ms"], "max_approval_ms": g["max_approval_ms"],
        "required_input_timeout_ms": g["required_input_timeout_ms"],
        "approval_issuers": [int(c["safety"]["approval_issuer"])] if c["safety"]["approval_issuer"] else [],
        "watchdog_status_topic": c["safety"]["watchdog_status_topic"] if c["safety"]["watchdog_in_loop"] else "",
        "required_input_topics": req, "required_input_types": types,
        "output_topic": "/fleet/nav_cmd_vel",
    }
    return p


def _ros_args(params):
    out = ["--ros-args"]
    for k, v in params.items():
        if isinstance(v, list):
            if not v:
                continue  # 빈 배열은 CLI로 넘길 수 없다(타입 추론 불가) → 노드 기본값(빈 목록)과 같다
            v = "[" + ",".join(f"'{x}'" if isinstance(x, str) else str(x) for x in v) + "]"
        elif isinstance(v, bool):
            v = "true" if v else "false"
        elif v == "":
            v = "''"
        out += ["-p", f"{k}:={v}"]
    return out


def build_plan(eff, host, domains, run_dir):
    """서비스 목록과 실행 메타(도메인·파티션)를 돌려준다. domains: {'single'|'edge'|'central': id}."""
    c = eff["contract"]["config"]
    prof = eff["contract"]["profile"]
    paths = (host or {}).get("paths", {})
    inst = os.path.expanduser(paths.get("capstone_install", str(REPO_ROOT / "capstone_ws/install/dist")))
    runner = PROFILE_RUNNER[prof]
    plan = {"profile": prof, "runner": runner, "services": [], "notes": [], "domains": domains}
    if runner == "mock_edge":
        env = _ros_env(eff, domains["single"], run_dir, host)
        gate_bin = f"{inst}/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"
        plan["services"] += [
            {"name": "edge_command_gate", "role": "single", "motor": "none", "stop_rank": 2,
             "cmd": _bash([ROS_SETUP, f"{inst}/setup.bash"], [gate_bin, *_ros_args(edge_gate_params(eff))]), "env": env,
             "ready": {"after_s": 2.0, "topics": [c["diagnostics"]["heartbeat_topic"]]}, "params": edge_gate_params(eff)},
            {"name": "synthetic_sensors", "role": "single", "motor": "none", "stop_rank": 1, "after": ["edge_command_gate"],
             "cmd": _bash([ROS_SETUP], ["python3", str(REPO_ROOT / "scripts/distributed/vnet/sensor_pub.py"), "86400"]), "env": env,
             "ready": {"after_s": 4.0, "topics": [c["sensor"]["lidar"]["topic"], c["sensor"]["wheel_odom"]["topic"]]}},
        ]
        plan["tf_authority"] = {}  # mock은 동적 TF 발행자가 없다(합성 /tf_static만)
        plan["witness_nodes"] = ["edge_command_gate"]
        plan["map_publisher"] = None
    elif runner == "replay_central":
        env = _ros_env(eff, domains["single"], run_dir, host)
        bag = paths.get("replay_bag")
        lib = f"{inst}/limo_capstone/lib/limo_capstone"
        slam_params = Path(run_dir) / "slam_params_used.yaml"   # 실행 폴더에 생성(원본 YAML 무수정; 기존 run_replay.sh와 같은 변환)
        rate = 1.0
        plan["generated_files"] = {str(slam_params): {"from": "capstone_ws/src/limo_capstone/config/integrated_slam_params.yaml",
                                                      "transform": "scan_topic: /scan_slam"}}
        st = [ROS_SETUP, f"{inst}/setup.bash"]
        plan["services"] += [
            {"name": "f4_icp", "role": "single", "motor": "none", "stop_rank": 3,
             "cmd": _bash(st, [f"{lib}/lidar_scan_matcher_odom_node", "--ros-args", "-p", "use_sim_time:=true"]), "env": env,
             "ready": {"after_s": 2.0, "topics": []}},
            {"name": "odom_tf_relay", "role": "single", "motor": "none", "stop_rank": 3, "after": ["f4_icp"],
             "cmd": _bash(st, [f"{lib}/odom_tf_relay_node", "--ros-args", "-p", "use_sim_time:=true", "-p", "active_odom_topic:=/odometry/lidar_odom",
                               "-p", "nav2_odom_topic:=/odom_nav2", "-p", "odom_frame:=odom", "-p", "base_frame:=base_footprint"]), "env": env,
             "ready": {"after_s": 1.0, "topics": []}},
            {"name": "slam_toolbox", "role": "single", "motor": "none", "stop_rank": 3, "after": ["odom_tf_relay"],
             "cmd": _bash(st, ["/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node", "--ros-args", "--params-file", str(slam_params),
                               "-p", "use_sim_time:=true"]), "env": env, "ready": {"after_s": 2.0, "topics": []}},
            {"name": "bag_player", "role": "single", "motor": "none", "stop_rank": 1, "after": ["slam_toolbox"],
             "cmd": _bash(st, ["ros2", "bag", "play", str(bag), "--clock", "100", "-r", str(rate), "--disable-keyboard-controls",
                               "--topics", "/scan", "/scan_slam", "/tf_static"]), "env": env,
             "ready": {"after_s": 3.0, "topics": ["/clock", "/scan"]}, "finite": True},
        ]
        plan["tf_authority"] = {"map->odom": "slam_toolbox", "odom->base_footprint": "odom_tf_relay_node"}
        plan["map_publisher"] = "slam_toolbox"
        plan["clock_publishers"] = ["rosbag2_player"]
        plan["witness_nodes"] = ["slam_toolbox", "odom_tf_relay_node", "lidar_scan_matcher_odom_node"]
        plan["notes"].append("bag의 /tf·/map·/odom은 재생하지 않는다(재계산 결과와 TF 발행 권한 충돌 방지 — 기존 검증과 같은 토픽 선택)")
    elif runner == "simulation":
        if c["compute"]["mode"] == "distributed":
            ds = paths.get("dist_sim_root")
            env = _ros_env(eff, domains["edge"], run_dir, host)
            env.update({"DS_EDGE_DOMAIN": str(domains["edge"]), "DS_CENTRAL_DOMAIN": str(domains["central"]),
                        "DS_APPROVAL_ISSUER": str(c["safety"]["approval_issuer"])})
            # 재현성: 위임 도구가 쓸 Edge 계약 사본을 고정한다(claude-02 권고). 비어 있으면 도구가 형제 worktree를 자동 탐색 → P14 WARN.
            if paths.get("dist_ws"):
                env["DIST_WS"] = os.path.expanduser(paths["dist_ws"])
            plan["services"].append({
                "name": "dist_sim_delegate", "role": "single", "motor": "virtual", "stop_rank": 1, "delegate": "run_dist_sim",
                "cmd": ["bash", str(Path(str(ds)) / "run_dist_sim.sh"), "up", str(Path(run_dir) / "dist_sim")], "env": env,
                "down_cmd": ["bash", str(Path(str(ds)) / "run_dist_sim.sh"), "down", str(Path(run_dir) / "dist_sim")],
                "ready": {"after_s": 15.0, "topics": []}, "available": bool(ds) and Path(str(ds), "run_dist_sim.sh").is_file(),
                "reason": "host.paths.dist_sim_root에 claude-02 run_dist_sim.sh가 없음"})
            plan["tf_authority"] = {"odom->base_footprint": "odom_tf_relay_node"}
            plan["map_publisher"] = None
            # claude-02 실측(Edge 도메인): ROS /cmd_vel endpoint 0. 가상 구동 경로는 Gate r12 출력(/cmd_vel_locked) → 시간 제한 중계 노드
            # `sim_drive_timeout`(파일 drive_timeout_relay.py — 파일 이름과 노드 이름이 다르다, claude-02 정정) → /sim/drive_cmd
            # → ros_gz parameter_bridge(노드 gz_bridge) → Ignition /cmd_vel. Central 도메인에는 구동 소비자 0개.
            # GZ_DRIVE_TIMEOUT_S=0이면 중계 노드 없이 gz_bridge가 /cmd_vel_locked를 직접 구독한다 → 마지막 명령을 잘라 줄 시간 제한이
            # 사라지므로(실차의 STM32 명령 타임아웃에 해당하는 층) 분산 sim에서는 허용하지 않는다: 값을 계약에서 명시적으로 넘기고,
            # 허용 목록에 gz_bridge-/cmd_vel_locked 조합을 넣지 않아 그 변형이 실행되면 P07R이 BLOCK한다.
            env["GZ_DRIVE_TIMEOUT_S"] = f"{c['safety']['sim_drive_timeout_ms'] / 1000.0:g}"
            plan["virtual_cmd_consumers"] = {"/cmd_vel": [], "/cmd_vel_locked": ["sim_drive_timeout"], "/sim/drive_cmd": ["gz_bridge"]}
            plan["witness_nodes"] = ["edge_command_gate", "sim_drive_timeout"]
            plan["notes"].append("run_dist_sim.sh는 Edge·브리지·Central Adapter만 띄운다(장기 실행형 up/down). Central SLAM·Nav2는 claude-02 "
                                 "run_gz_central.sh — 한 번 실행하고 끝나는 '시험 작업(job)'이라 서비스(up/down)로 정의하지 않는다")
            if c["algorithm"]["nav2"]["enabled"] or c["algorithm"]["slam"] != "none":
                stage = "nav" if c["algorithm"]["nav2"]["enabled"] else "slam"
                if c["algorithm"]["frontier"]["enabled"]:
                    stage = "explore"
                # claude-02가 알려 준 현재 계약(변경 없음): 입력은 환경 변수만, unshare -rn으로 자기 격리, 종료 코드 0 PASS/1 FAIL/3 DS_OUT 존재,
                # 마지막 줄 LEAK_CHECK=0|1. limoctl에는 아직 job 실행기가 없으므로 기록만 한다(실행하지 않음).
                plan["jobs"] = [{"name": f"central_{stage}", "kind": "finite_test",
                                 "cmd": ["bash", str(Path(str(ds)) / "central" / "run_gz_central.sh")],
                                 "env": {"STAGE": stage, "DS_OUT": str(Path(run_dir) / f"central_{stage}"), **({"DIST_WS": env["DIST_WS"]} if "DIST_WS" in env else {}),
                                         "DS_EDGE_DOMAIN": env["DS_EDGE_DOMAIN"], "DS_CENTRAL_DOMAIN": env["DS_CENTRAL_DOMAIN"],
                                         "DS_APPROVAL_ISSUER": env["DS_APPROVAL_ISSUER"]},
                                 "exit_codes": {"0": "PASS", "1": "FAIL", "3": "DS_OUT exists"}, "leak_line": "LEAK_CHECK=0|1"}]
                plan["services"].append({
                    "name": "central_autonomy", "role": "central", "motor": "none", "stop_rank": 0, "cmd": ["UNDEFINED"], "env": env,
                    "available": False,
                    "reason": f"SLAM/Nav2가 켜진 분산 sim의 장기 실행형 Central 구성이 없다(run_gz_central.sh는 STAGE={stage} 시험 작업). "
                              "limoctl job 실행기 미구현 — 계획의 jobs 항목 참조"})
        else:
            sim_inst = os.path.expanduser(paths.get("sim_install", ""))
            env = _ros_env(eff, domains["single"], run_dir, host)
            env["IGN_PARTITION"] = f"limoctl_{domains['single']}_{Path(run_dir).name}"   # 실행마다 고유(P06)
            args = ["use_sim_time:=true", f"start_explore:={'true' if c['algorithm']['frontier']['enabled'] else 'false'}"]
            plan["services"].append({
                "name": "gazebo_stack", "role": "single", "motor": "virtual", "stop_rank": 1,
                "cmd": _bash([ROS_SETUP, f"{sim_inst}/setup.bash"],
                             ["ros2", "launch", "limo_capstone", "limo_integrated_auto_mapping_sim_diff.launch.py", *args]), "env": env,
                "ready": {"after_s": 25.0, "topics": ["/clock", "/scan"]},
                "available": bool(sim_inst) and Path(sim_inst, "limo_description").is_dir(),
                "reason": "host.paths.sim_install에 limo_description이 설치돼 있지 않음"})
            # sim_diff launch의 실제 동적 TF 발행자: odom→base_footprint = odom_tf_relay_node(첫 Gazebo 실행 P10R에서 확인), map→odom = slam_toolbox
            plan["tf_authority"] = {"map->odom": "slam_toolbox", "odom->base_footprint": "odom_tf_relay_node"}
            plan["map_publisher"] = "slam_toolbox"
            plan["clock_publishers"] = ["ros_gz_bridge"]
            plan["witness_nodes"] = ["ros_gz_bridge", "slam_toolbox", "stall_detector_node"]
            # 가상 구동 경로: Safety Gate → /cmd_vel → ros_gz_bridge → Gazebo. 실제 모터가 아니다(P07에서 허용 목록으로 구분).
            plan["virtual_cmd_consumers"] = {"/cmd_vel": ["ros_gz_bridge"]}
    elif runner in ("real_onboard", "real_distributed"):
        plan.update(_real_plan(eff, runner))
    return plan


def _real_plan(eff, runner):
    """실차 계획(정적). 이 노트북에서는 실행하지 않는다 — 기존 현장 supervisor 설정 형식으로 만들어 검증만 한다."""
    c = eff["contract"]["config"]
    allow = eff["contract"]["derived"]["allow_motor_drive"]   # 항상 'false'(drive interlock 전)
    env = {"ROS_DOMAIN_ID": "77", "ROS_LOCALHOST_ONLY": "1", "RMW_IMPLEMENTATION": c["transport"]["rmw"]}
    launch = ["ros2", "launch", "limo_capstone", "limo_integrated_auto_mapping_real.launch.py", f"allow_motor_drive:={allow}",
              f"estimator_type:={c['algorithm']['odometry']}", "start_motion_watchdog:=true", "use_usb_resolver:=true",
              f"start_explore:={'true' if c['algorithm']['frontier']['enabled'] else 'false'}",
              f"use_depth_camera:={'true' if c['sensor']['depth']['enabled'] else 'false'}"]
    unavailable = "이 호스트는 LIMO가 아니다 — 실차 프로파일은 LIMO의 기존 supervisor로만 실행(현장 입회·사용자 승인 필요)"
    services = [{"name": "stack", "role": "edge", "motor": "real", "stop_rank": 9, "cmd": launch, "env": env,
                 "ready": {"after_s": 12, "topics": [c["sensor"]["lidar"]["topic"], "/stall_detector/status_json"]},
                 "available": False, "reason": unavailable}]
    out = {"tf_authority": {"odom->base_footprint": "odom_tf_relay_node", "map->odom": "slam_toolbox"}, "map_publisher": "slam_toolbox"}
    if runner == "real_distributed":
        services.append({"name": "edge_command_gate", "role": "edge", "motor": "none", "stop_rank": 5, "after": ["stack"],
                         "cmd": ["edge_command_gate", *_ros_args(edge_gate_params(eff))], "env": env,
                         "ready": {"after_s": 2, "topics": ["/edge/heartbeat"]}, "available": False, "reason": unavailable,
                         "params": edge_gate_params(eff)})
        services.append({"name": "ros_zenoh_adapter", "role": "edge", "motor": "none", "stop_rank": 4, "after": ["edge_command_gate"],
                         "cmd": ["UNIMPLEMENTED"], "env": env, "available": False,
                         "reason": "R-9: ROS↔Zenoh 어댑터 미구현(최종 전송 미결정)"})
        services.append({"name": "central_autonomy", "role": "central", "motor": "none", "stop_rank": 1, "cmd": ["UNASSIGNED"],
                         "env": {}, "available": False, "reason": "Central 도메인 미할당(사용자 결정) + R-9 어댑터 미구현"})
        out["notes"] = ["Central 후보: claude-02 central_autonomy.launch.py(시뮬 전용 검증) — 실차 도메인·전송 결정 후"]
    out["services"] = services
    return out


PROFILE_RUNNER = {
    "mock": "mock_edge", "replay": "replay_central", "simulation": "simulation",
    "real_onboard_locked": "real_onboard", "real_onboard_drive": "real_onboard",
    "real_distributed_locked": "real_distributed", "real_distributed_drive": "real_distributed",
}


def supervisor_view(plan):
    """기존 로봇 supervisor 설정 형식으로 변환(실차 계획 검증·전달용). 확장 필드는 제외."""
    keep = ("name", "cmd", "env", "after", "ready")
    return {"robot_id": "limo1", "server_url": "http://127.0.0.1:0", "token_file": "<host secrets.agent_token_file>",
            "services": [{k: s[k] for k in keep if k in s} for s in plan["services"]]}
