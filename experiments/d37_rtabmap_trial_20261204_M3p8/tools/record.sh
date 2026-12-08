#!/usr/bin/env bash
# 오프라인 재생용 기록(압축 RGB-D 쌍 + LiDAR·TF·odom·IMU). 사용: record.sh <새 폴더> [초] [record_relay 추가 인자…]
# 시험 런치(rtabmap:=false 또는 true)가 떠 있는 상태에서 같은 ROS 환경으로 실행. Ctrl-C 또는 시간 경과로 끝난다.
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; OUT="${1:?새 폴더}"; SEC="${2:-300}"; shift; [ $# -gt 0 ] && shift
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 2; }; mkdir -p "$OUT"
free_gb=$(df --output=avail -BG "$OUT" | tail -1 | tr -dc 0-9); [ "$free_gb" -ge 10 ] || { echo "여유 공간 ${free_gb} GB" >&2; exit 3; }
python3 -s -B "$H/record_relay.py" record "$@" > "$OUT/relay.log" 2>&1 & R=$!
python3 -s -B "$H/monitor.py" "$OUT/monitor.jsonl" --seconds "$SEC" > "$OUT/monitor.log" 2>&1 & M=$!
trap 'kill -INT $R $M 2>/dev/null || true' EXIT
timeout -s INT "$SEC" ros2 bag record -o "$OUT/bag" --max-bag-duration 120 \
  /rec/rgb/compressed /rec/depth/compressed /rec/camera_info /rec/status \
  /camera/depth/camera_info /scan /odom /imu /odometry/filtered /tf /tf_static /limo_status /safety/status > "$OUT/bag.log" 2>&1 || [ $? -eq 124 ] || true
sleep 1
n=$(ros2 bag info "$OUT/bag" 2>/dev/null | grep -F '/rec/depth/compressed' | grep -o 'Count: [0-9]*' | grep -o '[0-9]*' || echo 0)
echo "압축 깊이 장면 ${n:-0}개"; [ "${n:-0}" -gt 0 ] || { echo "FAIL 카메라 쌍이 하나도 기록되지 않음 → relay.log 확인" >&2; exit 4; }
echo "RECORD_OK $OUT"
