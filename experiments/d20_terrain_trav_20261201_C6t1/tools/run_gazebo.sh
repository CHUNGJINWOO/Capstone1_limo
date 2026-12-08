#!/usr/bin/env bash
# 격리 Gazebo 정지 장면 캡처(주행·로봇 모델 없음). 사용: run_gazebo.sh <run_id> [장면...]
# 전용 user/net/mount/pid namespace + 전용 /dev/shm, 호스트 NIC 없음. 이 실행의 프로세스는 pid namespace가 끝나며 함께 정리된다.
# 공용 잠금은 호출자가 잡는다(시험 규칙). 기존 run_id 폴더가 있으면 거부한다.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(dirname "$HERE")"
if [ "${1:-}" != --inner ]; then
  RUN="${1:?run_id}"; shift; OUT="$ROOT/runs/$RUN"
  mkdir "$OUT" || { echo "run_id 폴더가 이미 있거나 만들 수 없음: $OUT" >&2; exit 2; }
  mkdir "$OUT/sdf" "$OUT/log" "$OUT/home" "$OUT/cap"
  PYTHONDONTWRITEBYTECODE=1 python3 -B "$HERE/gz_scenes.py" "$OUT/sdf" > "$OUT/log/scenes.txt" || exit 2
  exec env -i PATH=/usr/bin:/bin HOME="$OUT/home" USER="${USER:-user}" LANG=C.UTF-8 DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" \
    unshare --user --map-root-user --net --mount --pid --fork --kill-child --mount-proc bash "$0" --inner "$OUT" "$@"
fi
shift; OUT="$1"; shift
mount -t tmpfs -o size=1g,mode=1777 d20-shm /dev/shm || { echo "전용 /dev/shm 마운트 실패" >&2; exit 3; }
ip link set lo up && ip link set lo multicast on && ip route add 224.0.0.0/4 dev lo
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=207 ROS_LOCALHOST_ONLY=1 IGN_PARTITION="d20_$(basename "$OUT")" IGN_IP=127.0.0.1 ROS_LOG_DIR="$OUT/log/ros" PYTHONDONTWRITEBYTECODE=1
{ echo "date=$(date -Is)"; grep ' /dev/shm ' /proc/self/mountinfo; ip -o link; ign gazebo --version | head -1; } > "$OUT/env.txt"
SCENES=("$@"); [ ${#SCENES[@]} -gt 0 ] || mapfile -t SCENES < "$OUT/log/scenes.txt"
rc_all=0
for S in "${SCENES[@]}"; do
  setsid ign gazebo -s -r -v 3 --headless-rendering "$OUT/sdf/$S.sdf" > "$OUT/log/$S.gz.log" 2>&1 & GZ=$!
  setsid ros2 run ros_gz_bridge parameter_bridge /terrain/depth@sensor_msgs/msg/Image[ignition.msgs.Image \
    /terrain/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU > "$OUT/log/$S.bridge.log" 2>&1 & BR=$!
  timeout 90 python3 -s -B "$HERE/gz_capture.py" "$OUT/cap/$S.npz" 8 > "$OUT/log/$S.capture.log" 2>&1; rc=$?
  echo "$S rc=$rc $(tail -1 "$OUT/log/$S.capture.log")"
  [ $rc = 0 ] || rc_all=1
  kill -INT -- -"$GZ" -"$BR" 2>/dev/null; sleep 2; kill -KILL -- -"$GZ" -"$BR" 2>/dev/null; wait "$GZ" "$BR" 2>/dev/null
  if [ $rc != 0 ] && [ "$S" = "${SCENES[0]}" ]; then echo "첫 장면 실패 → 중단"; break; fi
done
find "$OUT/home" -name 'ogre2.log' -exec grep -hE 'GL_RENDERER|Device Name|Vendor' {} + 2>/dev/null | sort -u | head -5 >> "$OUT/env.txt"
exit $rc_all
