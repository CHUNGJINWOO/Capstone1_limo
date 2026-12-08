# dist_sim 공통 환경 (source 전용). 경로를 하드코딩하지 않는다: DIST_WS 가 없으면 형제 worktree에서 install/dist 를 찾는다.
# Edge Gate·msgs 는 claude-01 소유의 빌드 산출물이며 **읽기 전용으로 source만** 한다(이 디렉터리는 그것을 수정하지 않는다).
DS_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -z "${DIST_WS:-}" ]; then
  for c in "$DS_HERE"/../../../Capstone1_limo_distributed_*/capstone_ws "$DS_HERE"/../../capstone_ws; do
    [ -f "$c/install/dist/setup.bash" ] && DIST_WS="$(cd "$c" && pwd)" && break
  done
fi
[ -f "${DIST_WS:-/nonexistent}/install/dist/setup.bash" ] || { echo "DIST_WS(install/dist 포함 workspace)를 찾지 못했습니다" >&2; return 2 2>/dev/null || exit 2; }
export DIST_WS
set +u; source /opt/ros/humble/setup.bash; source "$DIST_WS/install/dist/setup.bash"
export PYTHONNOUSERSITE=1 PYTHONPATH="$DS_HERE:${PYTHONPATH:-}"
# 승인된 대역(2026-11-26 사용자 승인, CP-G04): 서비스 포트 18500~18519, ROS_DOMAIN_ID 191~195. 191=Edge, 192=Central.
export DS_EDGE_DOMAIN="${DS_EDGE_DOMAIN:-191}" DS_CENTRAL_DOMAIN="${DS_CENTRAL_DOMAIN:-192}"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS2CLI_NO_DAEMON=1
case "$DS_EDGE_DOMAIN $DS_CENTRAL_DOMAIN" in *" 19"[1-5]|"19"[1-5]" "*) ;; esac
export PYTHONDONTWRITEBYTECODE=1   # 시험 중 __pycache__ 생성이 하네스 범위 지문을 바꾸지 않게
export DS_APPROVAL_ISSUER="${DS_APPROVAL_ISSUER:-9192}"   # 시뮬레이션용 승인 출처 라벨(Edge approval_issuers와 Adapter issuer_id에 공통 사용)
