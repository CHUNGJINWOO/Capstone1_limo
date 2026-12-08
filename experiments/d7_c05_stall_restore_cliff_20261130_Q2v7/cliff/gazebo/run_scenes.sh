#!/usr/bin/env bash
# [Claude-05] 계단·낙차 정지 장면 시험(시뮬, 로봇 이동 없음). 사용: run_scenes.sh <새 묶음 id> [장면...]
# 공용 flock을 직접 잡는다(바깥에서 감싸지 않음, 사용 중이면 rc 75). 장면마다 user+net+mount+PID namespace, 사설 /dev/shm.
set -u
BID="${1:?}"; shift; HERE="$(cd "$(dirname "$0")" && pwd)"; REPO="$(cd "$HERE/../../../.." && pwd)"
SCENES="${*:-flat drop step_up stairs_down_steep stairs_down_shallow}"; OUT="$HERE/runs/$BID"
if [ "$BID" != "--inner" ]; then
  [ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
  exec 9> "/tmp/d5-testbench-$(id -u).lock"; flock -n 9 || { echo '잠금 사용 중 — 시작하지 않음' >&2; exit 75; }
  mkdir -p "$OUT"; { echo "batch=$BID scenes=$SCENES start=$(date -Is)"; cat /proc/loadavg; echo "host_shm_fastrtps_before=$(ls /dev/shm | grep -c fastrtps)"; } > "$OUT/batch.txt"
  ( cd "$HERE/.." && sha256sum cliff_profile.py cliff_profile_node.py gazebo/*.py gazebo/*.sh gazebo/worlds/* ) > "$OUT/inputs.sha256"
  for S in $SCENES; do
    timeout --kill-after=10 120 unshare -rnmpf --mount-proc --kill-child bash -c \
      'mount -t tmpfs -o size=1g tmpfs /dev/shm && ip link set lo up && D5_ISOLATED=1 exec bash "$0" --inner "$1" "$2"' \
      "$HERE/run_scenes.sh" "$S" "$OUT/$S" 9>&- > "$OUT/$S.console.log" 2>&1
    echo "scene $S rc=$? $(date -Is)" | tee -a "$OUT/batch.txt"; sleep 2
  done
  echo "host_shm_fastrtps_after=$(ls /dev/shm | grep -c fastrtps) end=$(date -Is)" >> "$OUT/batch.txt"
  echo "BATCH_DONE $OUT"; exit 0
fi
# --inner: BID 자리에 --inner였고 shift 뒤 $1 장면, $2 기록 폴더
S="$1"; R="$2"
[ "${D5_ISOLATED:-}" = 1 ] || exit 2
[ "$(ip -o link show up | grep -vc ' lo:')" = 0 ] || exit 2
mkdir -p "$R/tmp" "$R/ros_log"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp IGN_PARTITION="d7cliff_$$_$(date +%s)" IGN_IP=127.0.0.1 \
  TMPDIR="$R/tmp" ROS_LOG_DIR="$R/ros_log" PYTHONDONTWRITEBYTECODE=1
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE ROS_SECURITY_ENABLE
SPAWN_Z="$(python3 -I -c "import json;print(json.load(open('$HERE/worlds/scenes.json'))['spawn_z'])")"
setsid ros2 launch "$HERE/cliff_static.launch.py" world:="$HERE/worlds/$S.sdf" spawn_z:="$SPAWN_Z" > "$R/launch.log" 2>&1 & L=$!
sleep 10
setsid ros2 bag record -o "$R/bag" /clock /cliff_observer_sim_only/observation /camera/depth_image /tf_static > "$R/record.log" 2>&1 & B=$!
sleep 25
grep 'process has died' "$R/launch.log" | cut -c1-200 > "$R/died_before_sigint.txt"
kill -INT -- -"$B"; for i in $(seq 1 60); do kill -0 "$B" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$B" 2>/dev/null
kill -INT -- -"$L"; for i in $(seq 1 60); do kill -0 "$L" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$L" 2>/dev/null
wait "$L" "$B" 2>/dev/null; echo done > "$R/finished"
