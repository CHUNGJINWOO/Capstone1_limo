#!/usr/bin/env bash
# [진단 2026-11-30 Claude-03] Nav2 controller_server를 활성화 단계별로 SIGINT해 종료값을 기록한다(격리 이름공간 안에서만, ROS 로컬 통신).
# 조건: notf_wait(TF 없음 → local costmap이 odom TF를 기다리며 Activating에 멈춘 상태에서 SIGINT, smoke abort와 같은 상태)
#       tf_active(TF 있음, 'Managed nodes are active' 뒤 SIGINT)   tf_early(TF 있음, lifecycle 시작 0.3 s 뒤 SIGINT = 활성화 도중)
# 사용: nav2_activation_interrupt.sh <기록 폴더> <Nav2 매개변수 yaml> <조건> <반복>
set -u
OUT="${1:?}"; PARAMS="${2:?}"; COND="${3:?}"; N="${4:?}"
[ "${D5_ISOLATED:-}" = 1 ] || { echo '격리 이름공간에서만' >&2; exit 2; }
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=198
mkdir -p "$OUT"
for i in $(seq 1 "$N"); do
  d="$OUT/$COND-$i"; mkdir "$d" || exit 3
  TFP=""
  if [ "$COND" != notf_wait ]; then
    setsid ros2 run tf2_ros static_transform_publisher --frame-id odom --child-frame-id base_footprint > "$d/tf_odom.log" 2>&1 & TFP="$TFP $!"
    setsid ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom > "$d/tf_map.log" 2>&1 & TFP="$TFP $!"
    setsid ros2 run tf2_ros static_transform_publisher --frame-id base_footprint --child-frame-id base_link > "$d/tf_base.log" 2>&1 & TFP="$TFP $!"
    sleep 1.5
  fi
  setsid ros2 run nav2_controller controller_server --ros-args --params-file "$PARAMS" -r cmd_vel:=/diag/cmd_vel > "$d/controller.log" 2>&1 & C=$!
  sleep 1.0
  setsid ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p autostart:=true -p "node_names:=['controller_server']" \
    -p bond_timeout:=0.0 > "$d/lifecycle.log" 2>&1 & M=$!
  case "$COND" in
    notf_wait) sleep 4.0 ;;
    tf_active) for k in $(seq 1 60); do grep -q 'Managed nodes are active' "$d/lifecycle.log" && break; sleep 0.25; done; sleep 1.0 ;;
    tf_early) sleep 0.3 ;;
  esac
  st="$(grep -c 'Managed nodes are active' "$d/lifecycle.log")"
  kill -INT -- -"$C"; kill -INT -- -"$M"          # 프로세스 그룹 전체(ros2 run 래퍼와 실제 노드) — nav2_ai2는 래퍼에만 보냈다
  # 첫 실행(02:1x)에서 활성화 대기 중인 controller는 SIGINT 뒤 400 s 동안 끝나지 않았다 → 10 s 뒤 SIGTERM, 5 s 뒤 SIGKILL로 단계를 기록한다.
  stage=INT; for k in $(seq 1 40); do kill -0 "$C" 2>/dev/null || break; sleep 0.25; done
  if kill -0 "$C" 2>/dev/null; then stage=TERM; kill -TERM -- -"$C"; for k in $(seq 1 20); do kill -0 "$C" 2>/dev/null || break; sleep 0.25; done; fi
  if kill -0 "$C" 2>/dev/null; then stage=KILL; kill -KILL -- -"$C"; fi
  wait "$C"; rc=$?; kill -KILL -- -"$M" 2>/dev/null; wait "$M" 2>/dev/null
  for p in $TFP; do kill -INT -- -"$p" 2>/dev/null; done; sleep 1; for p in $TFP; do kill -KILL -- -"$p" 2>/dev/null; done; wait 2>/dev/null   # nav2_ai3: 래퍼에만 보내 멈춤
  # 종료값: 128+신호(예 134 = SIGABRT). 'terminate called'는 abort의 직접 문구.
  echo "$COND run=$i stop_stage=$stage controller_rc=$rc managed_active_before_sigint=$st terminate_called=$(grep -c 'terminate called' "$d/controller.log")" | tee -a "$OUT/summary.txt"
done
