#!/usr/bin/env bash
# 기본 DDS 또는 시험 전용 SHM을 자식 프로세스에만 적용한다.
set -euo pipefail
if [ "$#" -lt 3 ]; then echo '사용법: run_profile.sh default|shm XML경로 명령 [인자...]' >&2; exit 2; fi
profile=$1
xml=$2
shift 2
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
case "$profile" in
  default)
    [ ! -f "$PWD/DEFAULT_FASTRTPS_PROFILES.xml" ] || { echo '현재 디렉터리에 기본 XML이 있어 실행을 중단합니다' >&2; exit 4; }
    echo '시험 프로세스: 기본 Fast DDS 프로파일, XML 환경변수 미지정' >&2
    exec "$@"
    ;;
  shm)
    script_dir=$(cd "$(dirname "$0")" && pwd)
    exec "$script_dir/shm_process.sh" "$xml" "$@"
    ;;
  *) echo '알 수 없는 프로파일' >&2; exit 3 ;;
esac
