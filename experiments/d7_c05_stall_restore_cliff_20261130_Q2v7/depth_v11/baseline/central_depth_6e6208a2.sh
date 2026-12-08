#!/usr/bin/env bash
# [Claude-05 2026-11-30] 노트북에서 실행 중인 Central 그래프(namespace) 안에서 Depth 점검·지도 관측 도구를 돌린다.
# central_map.sh와 같은 진입 방식이다. 두 도구 모두 **구독만** 하며 속도·승인·주행 요청을 내지 않는다. 아무것도 지우지 않는다.
# 사용: central_depth.sh <Central 기록 폴더> <V6 실행 사본> check <새 결과.json> [초]
#       central_depth.sh <Central 기록 폴더> <V6 실행 사본> observe <새 폴더>        (Ctrl-C로 끝내면 저장한다)
# 통합 지도 병합은 namespace가 필요 없다(SAVE 뒤):
#       python3 <V6>/candidate/central/depth_map_tool.py merge --obs <폴더>/depth_obs.json --map <원본 map.yaml> --out <결과 폴더> --site real
set -u
usage() { echo "사용: $0 <Central 기록 폴더> <V6> check <새 결과.json> [초] | observe <새 폴더>" >&2; exit 2; }
[ $# -ge 4 ] || usage
OUT="$1"; V6="$(cd "$2" && pwd)" || usage; CMD="$3"
case "$CMD" in
  check)   [ $# -le 5 ] || usage; TOOL="$V6/candidate/central/depth_field_check.py"; ARGS=(--out "$(realpath -m "$4")" --seconds "${5:-15}") ;;
  observe) [ $# -eq 4 ] || usage; TOOL="$V6/candidate/central/depth_map_tool.py"; ARGS=(observe --out "$(realpath -m "$4")") ;;
  *) usage ;;
esac
XML="$V6/candidate/central/fastdds_shm_local.xml"
[ -f "$TOOL" ] && [ -f "$XML" ] || { echo "도구 또는 DDS 설정이 없다: $V6" >&2; exit 2; }
GPID="$(sed -n 's/^central_graph://p' "$OUT/pids.txt" 2>/dev/null)"
[[ "$GPID" =~ ^[0-9]+$ ]] && kill -0 "$GPID" 2>/dev/null || { echo "실행 중인 central_graph를 찾지 못함($OUT/pids.txt)" >&2; exit 2; }
[ "$(readlink "/proc/$GPID/ns/net")" != "$(readlink /proc/self/ns/net)" ] || { echo "pid $GPID 는 격리 namespace가 아니다" >&2; exit 2; }
exec nsenter -t "$GPID" --user --net --mount --preserve-credentials -- bash -c '
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  unset ROS_DISCOVERY_SERVER ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY ROS_SECURITY_KEYSTORE ROS_SECURITY_ENCLAVE_OVERRIDE FASTDDS_DEFAULT_PROFILES_FILE
  export ROS_DOMAIN_ID=223 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$1" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
  tool="$2"; shift 2
  exec python3 -s -B "$tool" "$@"
' central_depth "$XML" "$TOOL" "${ARGS[@]}"
