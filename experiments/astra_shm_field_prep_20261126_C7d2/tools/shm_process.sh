#!/usr/bin/env bash
# 시험 소유 프로세스에만 지정한 XML을 적용한다. 인자로 전달된 명령을 실행한다.
set -euo pipefail
if [ "$#" -lt 2 ]; then echo '사용법: shm_process.sh XML경로 명령 [인자...]' >&2; exit 2; fi
xml=$1
shift
expected=c6f672b01bdf060c080e3770ee0f422471c790fac844ff61659305bc349bff16
[ -f "$xml" ] || { echo 'SHM XML 없음' >&2; exit 3; }
actual=$(sha256sum "$xml" | awk '{print $1}')
[ "$actual" = "$expected" ] || { echo 'SHM XML 해시 불일치' >&2; exit 4; }
export FASTRTPS_DEFAULT_PROFILES_FILE="$xml"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
echo "시험 프로세스 XML=$xml SHA256=$actual" >&2
exec "$@"
