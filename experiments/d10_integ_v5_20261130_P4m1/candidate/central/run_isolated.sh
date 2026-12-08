#!/usr/bin/env bash
# 한 실행에만 로컬 DDS 설정을 적용한다. 네트워크 격리 실패 시 ROS 프로세스를 시작하지 않는다.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
run_id=${1:?새 실행 ID가 필요합니다}
[[ $run_id =~ ^[A-Za-z0-9_-]+$ ]] || exit 2
shift
# LH=1은 Fast DDS에 기본 SHM을 다시 붙일 수 있다. 실제 범위는 lo-only netns와 XML로 통제한다.
profile=${D3_DDS_PROFILE:-}
if [[ -z $profile ]]; then
  profile=udp_loopback
  fixed2=false; variant=orig; replay_bag=; stream=mapping
  for arg in "$@"; do
    case "$arg" in
      depth:=true) profile=shm_local ;;
      decoder_executable:=?*) profile=shm_local ;;
      fixed2:=*) fixed2=${arg#*:=} ;;
      fixed2_variant:=*) variant=${arg#*:=} ;;
      replay_bag:=*) replay_bag=${arg#*:=} ;;
      replay_stream:=*) stream=${arg#*:=} ;;
    esac
  done
  if [[ $fixed2 == true && $variant == v3 ]] || [[ -n $replay_bag && $stream == depth ]]; then profile=shm_local; fi
fi
ns=(-rn)
case "$profile" in
  udp_loopback) xml=fastdds_loopback.xml ;;
  shm_local) xml=fastdds_shm_local.xml; ns=(-rnm) ;;
  shm_only) xml=fastdds_shm_only.xml; ns=(-rnm) ;;
  *) echo "지원하지 않는 D3 로컬 프로파일: $profile" >&2; exit 2 ;;
esac
mkdir -p "$here/runs"
run="$here/runs/$run_id"
mkdir "$run"
exec unshare "${ns[@]}" bash -eo pipefail -c '
  here=$1; run=$2; xml=$3; shift 3
  ip link set lo up || { echo D3_ISOLATION_INIT_FAILED >&2; exit 3; }
  if [[ $xml == fastdds_shm_* ]]; then
    # 새 mount namespace에만 붙이고, 호스트 SHM으로 폴백하지 않는다.
    # D5 변경: 1g → 4g. 참가자마다 SHM 구획(segment_size 64 MB)을 만들며, Nav2까지 합친 D5 그래프(참가자 약 18개)는
    # 1 GB를 넘겨 뒤에 시작한 프로세스의 SHM 초기화가 실패했다(runs/v02). tmpfs는 실제로 쓴 페이지만 메모리를 쓴다.
    if ! mount --make-rprivate / || ! mount -t tmpfs -o size=4g,mode=1777,nosuid,nodev d3-local-shm /dev/shm; then
      echo D3_SHM_INIT_FAILED >&2
      exit 3
    fi
  fi
  source /opt/ros/humble/setup.bash
  # 선택한 기존 overlay를 읽기만 한다. explore_lite가 필요한 경우에만 전달한다.
  if [[ -n "${D3_OVERLAY_SETUP:-}" ]]; then source "$D3_OVERLAY_SETUP"; fi
  unset FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER CYCLONEDDS_URI ZENOH_ROUTER_CONFIG_URI
  export ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=223 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTRTPS_DEFAULT_PROFILES_FILE="$here/$xml"
  export ROS_LOG_DIR="$run/ros" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  exec "$@" "run_dir:=$run"
' bash "$here" "$run" "$xml" "$@" > "$run/launcher.log" 2>&1
