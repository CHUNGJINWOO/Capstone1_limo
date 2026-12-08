#!/usr/bin/env bash
# 미들웨어 비교용 환경 선택(시스템 설치는 건드리지 않고 LD_LIBRARY_PATH·AMENT_PREFIX_PATH 앞에만 둔다). 사용: variant_env.sh <변형> <명령...>
#  sys   : /opt/ros/humble 그대로(Fast DDS 2.6.12 apt, rmw 6.2.11 apt)
#  p0    : Fast DDS 2.6.12 소스 빌드 원본(대조: 소스 빌드 자체의 영향)
#  p1    : + F1 백포트(PR #2898 reader 부분)          p2 : + F1 + F2(PR #2857)
#  r1    : rmw_fastrtps 6.2.11 + ACL(PR #697), Fast DDS는 시스템판
#  p2r1  : p2 + r1 (통합본)
#  vx    : Vulcanexus Humble 2.10.0 overlay(Fast DDS 2.14.7, Fast CDR 1.1.1, rmw 2.10.0)   vxr : vx + Vulcanexus용 rmw ACL 수정본(있을 때)
# 한 프로세스에 두 판본이 섞이지 않게: 호출자는 READY 줄(/proc/self/maps)로 실제 적재 경로를 확인한다.
set -euo pipefail
V="$1"; shift
R="$(cd "$(dirname "$0")/.." && pwd)"; B="$R/build_iso"; X="$R/vx_iso/prefix/opt/vulcanexus/humble"
set +u; source /opt/ros/humble/setup.bash; set -u
pre() { export LD_LIBRARY_PATH="$1/lib:${LD_LIBRARY_PATH:-}"; }
case "$V" in
  sys) ;;
  p0) pre "$B/install_p0";; p1) pre "$B/install_p1";; p2) pre "$B/install_p2";;
  r1) pre "$B/install_r1";;
  p2r1) pre "$B/install_p2"; pre "$B/install_r1";;
  vx) pre "$X"; export AMENT_PREFIX_PATH="$X:${AMENT_PREFIX_PATH:-}";;
  vxr) pre "$X"; export AMENT_PREFIX_PATH="$X:${AMENT_PREFIX_PATH:-}"; pre "$B/install_vxr";;
  *) echo "unknown variant $V" >&2; exit 2;;
esac
export D5_VARIANT="$V"
exec "$@"
