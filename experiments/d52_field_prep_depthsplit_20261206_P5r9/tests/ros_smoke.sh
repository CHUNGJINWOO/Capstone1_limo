#!/usr/bin/env bash
# [노트북, 격리] 실제 ros2 로 record_scene.sh 를 세 경우 실행한다. 사용: ros_smoke.sh <새 출력 폴더>
set -u
H="$(cd "$(dirname "$0")/.." && pwd)"; OUT=${1:?새 출력 폴더}; [ ! -e "$OUT" ] || { echo "이미 있음" >&2; exit 2; }; mkdir -p "$OUT/home/Capstone1_limo/robot_ws/install"; : > "$OUT/home/Capstone1_limo/robot_ws/install/setup.bash"; OUT=$(realpath "$OUT")
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=40 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$OUT/roslog"
run() {  # run <이름> <기대 종료 코드> <가짜 스택 인자…>
  local name=$1 want=$2; shift 2
  /usr/bin/python3 -B "$H/tests/ros_fake_stack.py" --seconds 45 "$@" > "$OUT/$name.stack.log" 2>&1 & local p=$!
  read -t 4 <> <(:)
  # NO_SOURCE 를 쓰지 않는다: ROS 설정 파일을 실제로 읽는 경로까지 시험한다(robot_ws 자리는 빈 파일)
  HOME="$OUT/home" bash "$H/field/record_scene.sh" "$OUT/scenes" "$name" 5 code=smoke > "$OUT/$name.log" 2>&1; local got=$?
  kill -INT $p 2>/dev/null; wait $p 2>/dev/null
  echo "$name 기대 $want 결과 $got $( [ $got = $want ] && echo OK || echo MISMATCH )"; tail -n 1 "$OUT/$name.log"
}
run good 0
run no_depth 1 --no-depth
run unlocked 5 --output /cmd_vel
