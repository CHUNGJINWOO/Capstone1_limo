#!/usr/bin/env bash
# [읽기 전용] 로봇에서 실제로 쓰는 소스·설정·설치 경로·해시·프로세스를 표준출력으로 낸다. 로봇에 파일을 만들지 않는다.
# 노트북에서:  ssh ROBOT_USER@<LIMO> 'bash -s' < capture_provenance_robot.sh > <노트북 파일>
# 토큰·비밀 파일은 읽지 않는다. 환경변수는 ROS·DDS·스레드 항목만 낸다.
set -u
H=/home/ROBOT_USER
sec() { printf '\n===== %s =====\n' "$*"; }
sec meta; date '+%F %T %z'; cat /proc/sys/kernel/random/boot_id; uptime -s; uname -r
sec packages; dpkg-query -W -f='${Package} ${Version}\n' ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rmw-fastrtps-cpp ros-humble-fastrtps 2>/dev/null
sec overlays
for d in "$H"/Capstone1_limo/robot_ws/install "$H"/Capstone1_limo/mc_trial_ws/install "$H"/astra_candidate_Q8v3_20261126/install \
         "$H"/limo_base_r3_C7d2_20261126/install "$H"/limo_filter_env_overlay_20261126 "$H"/limo_nav2_lidar_overlay_20261127 \
         "$H"/limo_lowload_v3_20261126 "$H"/limo_lowload_config_20261126; do
  [ -e "$d" ] && echo "present $d" || echo "MISSING $d"
done
sec 'hash: python sources and launch/config in the overlays used'
for d in "$H"/Capstone1_limo/mc_trial_ws/install/limo_capstone "$H"/Capstone1_limo/mc_trial_ws/install/limo_robot_agent \
         "$H"/Capstone1_limo/mc_trial_ws/install/limo_depth_obstacles "$H"/limo_nav2_lidar_overlay_20261127 "$H"/limo_filter_env_overlay_20261126 \
         "$H"/limo_lowload_v3_20261126 "$H"/limo_lowload_config_20261126; do
  [ -e "$d" ] || continue
  find -L "$d" -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.xml' -o -name '*.sh' -o -name '*.bash' -o -name '*.json' \) \
    ! -path '*/__pycache__/*' ! -name '*token*' ! -name '*auth*' -exec sha256sum {} + 2>/dev/null | sort -k2
done
sec 'hash: binaries and libraries (base, astra, slam params)'
for f in "$H"/limo_base_r3_C7d2_20261126/install/limo_base/lib/limo_base/limo_base \
         "$H"/astra_candidate_Q8v3_20261126/install/astra_camera/lib/libastra_camera.so \
         "$H"/Capstone1_limo/robot_ws/install/limo_base/lib/limo_base/limo_base; do
  [ -f "$f" ] && sha256sum "$f" || echo "MISSING $f"
done
sec 'deployed source trees (limo_robot_agent, limo_capstone)'
for d in "$H"/Capstone1_limo/mc_trial_ws/src/limo_robot_agent "$H"/Capstone1_limo/mc_trial_ws/src/limo_capstone "$H"/Capstone1_limo/robot_ws/src/limo_capstone; do
  [ -d "$d" ] || continue
  find "$d" -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.xml' -o -name '*.xacro' -o -name '*.urdf' \) ! -path '*/__pycache__/*' -exec sha256sum {} + | sort -k2
done
sec git
for d in "$H"/Capstone1_limo "$H"/capstone_ws; do [ -d "$d/.git" ] && { echo "$d"; git -C "$d" rev-parse HEAD; git -C "$d" status --short | head -50; }; done
sec 'supervisor config in use'; for f in /tmp/mc3f_supervisor.json; do [ -f "$f" ] && { sha256sum "$f"; cat "$f"; } || echo "MISSING $f"; done
sec 'running ROS processes (command line and ROS/DDS/thread environment only)'
for p in $(pgrep -f 'ros2|astra|component_container|limo_|ydlidar|stall_detector|motion_watchdog|robot_agent|slam_toolbox|nav2'); do
  [ -r "/proc/$p/cmdline" ] || continue
  printf 'pid %s: ' "$p"; tr '\0' ' ' < "/proc/$p/cmdline" | cut -c1-600
  tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -E '^(ROS_DOMAIN_ID|ROS_LOCALHOST_ONLY|RMW_IMPLEMENTATION|FASTRTPS_DEFAULT_PROFILES_FILE|OPENBLAS_NUM_THREADS|OMP_NUM_THREADS|AMENT_PREFIX_PATH)=' | sed 's/^/    /'
done
sec power; cat /sys/class/powercap/intel-rapl/intel-rapl:0/constraint_*_power_limit_uw 2>/dev/null
echo; echo '===== end ====='
