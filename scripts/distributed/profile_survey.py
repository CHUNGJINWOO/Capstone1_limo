#!/usr/bin/env python3
"""기존 launch 파일의 인자·고정 환경·모터 경로 단서를 **읽기 전용**으로 목록화한다(Execution Profile 설계의 조사 근거).

설계가 "기존 launch·YAML 재사용"을 전제로 하므로, 새 구조를 만들기 전에 실제로 어떤 인자(선택지·기본값)와 어떤 하드 규칙이 이미 있는지
증거로 남긴다. 정규식 휴리스틱이며 launch를 실행하거나 import하지 않는다(모터·ROS 그래프에 닿지 않음).
사용: profile_survey.py <저장소 루트> <출력 JSON(새 파일)>
"""
import json
import re
import sys
from pathlib import Path

root, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
if out.exists():
    sys.exit(f"{out} 이미 존재 — 새 경로를 쓰세요")
FILES = [
    "capstone_ws/src/limo_capstone/launch/limo_integrated_auto_mapping_real.launch.py",
    "capstone_ws/src/limo_capstone/launch/limo_integrated_auto_mapping_sim_diff.launch.py",
    "capstone_ws/src/limo_capstone/launch/limo_integrated_auto_mapping_sim.launch.py",
    "capstone_ws/src/limo_capstone/launch/limo_mc3f_sim.launch.py",
    "capstone_ws/src/limo_fleet_bringup/launch/isolated_locked.launch.py",
    "fleet_control/integrated_sim/integrated_sim.launch.py",
    "fleet_control/gazebo/localized_sim.launch.py",
]
res = {}
for f in FILES:
    t = (root / f).read_text(errors="ignore")
    args = re.findall(r"DeclareLaunchArgument\(\s*'(\w+)'(?:,\s*default_value=([^,)\n]+))?(?:,\s*choices=(\[[^\]]*\]))?", t)
    res[f] = {
        "launch_args": [{"name": n, "default": d.strip() if d else None, "choices": c or None} for n, d, c in args],
        "mentions": {k: (k in t) for k in ("allow_motor_drive", "/limo_driver/cmd_vel", "use_sim_time", "ros_gz", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY",
                                            "motion_watchdog", "stall_detector_node", "limo_base", "ydlidar", "astra")},
        "raises_runtime_error": len(re.findall(r"raise RuntimeError", t)),
    }
cfg = sorted(str(p.relative_to(root)) for p in (root / "capstone_ws/src/limo_capstone/config").glob("*.yaml"))
out.write_text(json.dumps({"launch_files": res, "limo_capstone_config_yaml": cfg}, ensure_ascii=False, indent=1) + "\n")
for f, d in res.items():
    print(f"{len(d['launch_args']):3d} args  raises={d['raises_runtime_error']:2d}  {f}")
