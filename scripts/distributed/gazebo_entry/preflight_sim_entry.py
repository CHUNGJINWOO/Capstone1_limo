#!/usr/bin/env python3
"""Gazebo 분산 통합 실행 진입점 준비 상태 점검 — 읽기 전용(아무 프로세스도 기동하지 않는다).

## 왜 필요한가
분산 구성의 시뮬레이션 프로파일(SIMULATION: Gazebo 노드가 LIMO 역할, 노트북 역할 노드는 별도 도메인/네임스페이스)을
실제로 띄우기 전에, 필요한 도구·패키지·월드·launch 인자가 갖춰졌는지 먼저 확인한다. 부족한 것을 설치하거나 고치지 않고
**보고만** 한다. 새 launch 프레임워크를 만들지 않고 기존 `limo_integrated_auto_mapping_sim_diff.launch.py`를 그대로 재사용하는 것이 전제다.

## 출력
항목별 OK / MISSING 과 "역할 배치표"(Edge 역할 / Central 역할 노드가 기존 launch의 어느 부분인지). JSON을 새 파일로 저장한다.
## 한계
존재 확인만 한다(기동·동작 검증 아님). Gazebo 실행 결과는 실제로 실행해야만 알 수 있으며 이 점검은 그 대체물이 아니다.
사용: preflight_sim_entry.py <저장소 루트> <출력 JSON(새 파일)>
"""
import json
import re
import shutil
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
OUT = Path(sys.argv[2])
if OUT.exists():
    sys.exit(f"{OUT} 이미 존재 — 새 경로를 쓰세요")

ROS = Path("/opt/ros/humble/share")
checks = []


def chk(name, ok, detail=""):
    checks.append({"item": name, "ok": bool(ok), "detail": detail})


for exe in ("ign", "gz", "g++", "unshare"):
    chk(f"실행 파일 {exe}", shutil.which(exe) is not None, shutil.which(exe) or "")
for pkg in ("ros_gz_sim", "ros_gz_bridge", "nav2_bringup", "slam_toolbox", "robot_localization", "rmw_cyclonedds_cpp", "rmw_zenoh_cpp"):
    # 시스템 설치(apt) 또는 워크스페이스 소스 빌드(capstone_ws/src/<pkg>) 중 하나면 사용 가능하다(robot_localization은 후자).
    src_ws = (ROOT / "capstone_ws/src" / pkg).exists()
    chk(f"ROS 패키지 {pkg}", (ROS / pkg).exists() or src_ws, "apt" if (ROS / pkg).exists() else ("워크스페이스 소스" if src_ws else ""))

launch = ROOT / "capstone_ws/src/limo_capstone/launch/limo_integrated_auto_mapping_sim_diff.launch.py"
text = launch.read_text()
args = re.findall(r"DeclareLaunchArgument\('(\w+)'", text)
chk("기존 시뮬 launch 존재", launch.exists(), str(launch.relative_to(ROOT)))
for a in ("use_sim_time", "world", "start_explore"):
    chk(f"launch 인자 {a}", a in args)
m = re.search(r"default_world\s*=\s*(.+)", text)
chk("기본 월드 정의", bool(m), m.group(1).strip() if m else "")
worlds = list((ROOT / "capstone_ws/src/limo_capstone").rglob("*.sdf")) + list((ROOT / "capstone_ws/src/limo_capstone").rglob("*.world"))
chk("월드 파일(.sdf/.world) 존재", len(worlds) > 0, f"{len(worlds)}개")
chk("분산 빌드 산출물 install/dist", (ROOT / "capstone_ws/install/dist/limo_dist_edge").exists(), "limo_dist_edge 설치본")

placement = {
    "Edge 역할(= LIMO 자리, Gazebo가 센서·구동 담당)": [
        "ign gazebo + ros_gz_bridge(센서·/cmd_vel 브리지)", "Edge Command Gate(limo_dist_edge)", "Motion Watchdog / Safety Gate(기존 limo_capstone)"],
    "Central 역할(= 노트북 자리)": [
        "F4 ICP + odom_tf_relay (기존 limo_capstone)", "slam_toolbox", "Nav2", "Frontier(explore_lite)", "Rust Central 링크(limo_link) — ROS↔Zenoh 브리지 필요(미구현)"],
    "분리 방법(제안, 미검증)": ["별도 ROS_DOMAIN_ID/네임스페이스 또는 비특권 netns로 두 역할을 나눈다. 두 역할 사이는 Zenoh/DDS 경계(Allowlist)만."],
}
OUT.write_text(json.dumps({"checks": checks, "placement": placement, "launch_args": args}, ensure_ascii=False, indent=1) + "\n")
bad = [c for c in checks if not c["ok"]]
for c in checks:
    print(("OK     " if c["ok"] else "MISSING"), c["item"], c["detail"])
print("SIM_ENTRY_PREFLIGHT", "READY(존재 확인)" if not bad else f"MISSING {len(bad)}")
