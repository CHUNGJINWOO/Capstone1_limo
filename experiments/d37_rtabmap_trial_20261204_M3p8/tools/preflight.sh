#!/usr/bin/env bash
# 시험 전 점검(읽기만). 다른 맵핑·주행·웹 프로세스나 카메라 점유가 있으면 실패. 아무것도 끄지 않는다.
# 사용: preflight.sh <저장할 폴더>   (ROS 환경을 source 한 셸에서)
set -u
OUT="${1:?저장 폴더}"; bad=0
no() { echo "FAIL $*"; bad=1; }
for p in slam_toolbox amcl explore_lite nav2_controller controller_server light_navigation light_mapping.launch fleet_agent mapping_worker \
         localization_worker limo_cam_record marker_ctl rmf_ astra_camera_node component_container ydlidar_ros2 limo_base ekf_node rtabmap; do
  found=$(pgrep -af -- "$p" | grep -v "preflight.sh" || true)
  [ -n "$found" ] && no "실행 중: $p → $(echo "$found" | head -2 | cut -c1-120)"
done
for v in /dev/video*; do [ -e "$v" ] && command -v fuser >/dev/null && fuser "$v" >/dev/null 2>&1 && no "카메라 장치 점유: $v"; done
if command -v ros2 >/dev/null; then
  nodes=$(timeout 8 ros2 node list --no-daemon 2>/dev/null | grep -v '^$' || true)
  [ -n "$nodes" ] && no "ROS 노드가 이미 있음: $(echo "$nodes" | tr '\n' ' ' | cut -c1-200)"
else no "ros2 명령이 없음(source 필요)"; fi
[ -d "$OUT" ] || no "저장 폴더가 없음: $OUT"
free_gb=$(df --output=avail -BG "$OUT" 2>/dev/null | tail -1 | tr -dc 0-9)
[ "${free_gb:-0}" -ge 10 ] || no "여유 공간 ${free_gb:-?} GB (10 GB 필요)"
ls "$OUT"/*.db >/dev/null 2>&1 && echo "참고: 폴더에 기존 DB 가 있음(열지 않음): $(ls "$OUT"/*.db | tr '\n' ' ')"
dpkg -s ros-humble-rtabmap-slam >/dev/null 2>&1 && echo "RTAB-Map: 설치됨 $(dpkg -s ros-humble-rtabmap-slam | grep '^Version')" || echo "RTAB-Map: 설치 안 됨 → rtabmap:=false 기록 전용"
[ $bad -eq 0 ] && echo PREFLIGHT_OK || echo PREFLIGHT_FAIL
exit $bad
