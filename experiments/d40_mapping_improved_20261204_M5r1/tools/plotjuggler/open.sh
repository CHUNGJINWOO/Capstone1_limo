#!/usr/bin/env bash
# PlotJuggler 열기. 사용: open.sh <timeline.py 결과 폴더>      → timeline.csv + 레이아웃
#                        open.sh <rosbag2 폴더>          → bag 을 열고 bag 레이아웃(주제 선택 창에서 OK)
#                        open.sh bag                          → 빈 창 + bag 레이아웃(File > Load data 로 metadata.yaml 선택)
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$H/../../../.." && pwd)"; P="$ROOT/local_data/pkg_1204"
set +u; source /opt/ros/humble/setup.bash
[ -f "$ROOT/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash" ] && source "$ROOT/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"   # LimoStatus 형식
source "$P/env.sh"
if [ "${1:?폴더 또는 bag}" = bag ]; then exec ros2 run plotjuggler plotjuggler -n --disable_opengl -l "$H/bag.xml"; fi
if [ -f "$1/metadata.yaml" ]; then exec ros2 run plotjuggler plotjuggler -n --disable_opengl -d "$(realpath "$1")/metadata.yaml" -l "$H/bag.xml"; fi
D="$(realpath "$1")"; [ -s "$D/timeline.csv" ] || { echo "timeline.csv 가 없음: $D" >&2; exit 2; }
[ -e "$D/plotjuggler_timeline.xml" ] || cp "$H/timeline.xml" "$D/plotjuggler_timeline.xml"
cd "$D"; exec ros2 run plotjuggler plotjuggler -n --disable_opengl -d "$D/timeline.csv" -l "$D/plotjuggler_timeline.xml"
