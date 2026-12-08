# 공통 환경: 저장소 루트 기준 상대 경로만 사용(환경 독립). 빌드 산출물은 capstone_ws/build|install/dist* (gitignore 대상).
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
WS="$REPO_ROOT/capstone_ws"
set +u
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1   # A5: ~/.local numpy 2.x가 시스템 cv_bridge/OpenCV와 충돌하지 않게 (신규 프로파일 한정)
PKGS="limo_dist_msgs limo_dist_edge limo_depth_codec"
