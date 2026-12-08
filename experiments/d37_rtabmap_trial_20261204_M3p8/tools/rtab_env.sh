# source 해서 쓴다. 시스템에 RTAB-Map 이 있으면 그대로, 없으면 local_data/pkg_1204(시스템 변경 없는 압축 해제본)를 앞에 붙인다.
set +u
source /opt/ros/humble/setup.bash
if [ ! -d /opt/ros/humble/share/rtabmap_slam ]; then
  _rt_env="${RTAB_LOCAL_ENV:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)/local_data/pkg_1204/env.sh}"
  [ -f "$_rt_env" ] && source "$_rt_env"
fi
