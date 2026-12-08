#!/usr/bin/env bash
# 공용 시험 잠금(/tmp/d5_vnet.lock)을 얻은 뒤 합성 EKF 비교 → 종단 고장 주입 → UART 고장 주입 회귀를 차례로 돌린다. 사용: run_all_locked.sh <실행 꼬리표>
set -u
HERE="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$HERE/../../.." && pwd)"; N=${1:?꼬리표}
exec 9>/tmp/d5_vnet.lock
flock -w 3600 9 || { echo "잠금을 얻지 못함" >&2; exit 9; }
echo "$(date +%T) lock acquired"
S="$HERE/runs/synth_$N"; [ ! -e "$S" ] || exit 2; mkdir -p "$S"
sha256sum "$HERE"/ekf/*.py "$HERE"/ekf/*.yaml > "$S/inputs.sha256"
timeout --kill-after=5 150 unshare -rn bash -c 'ip link set lo up; ip link set lo multicast on; export ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$2/roslog"; source /opt/ros/humble/setup.bash; exec /usr/bin/python3 -s -u "$1/ekf/synth_ekf.py" "$2/result.json"' x "$HERE" "$S" > "$S/table.txt" 2>&1; echo "synth exit=$?"
bash "$HERE/tests/run_e2e_localization.sh" "$N" > /dev/null 2>&1; echo "e2e exit=$?"
bash "$HERE/tests/run_recovery.sh" "$N" > /dev/null 2>&1; echo "recovery exit=$?"
echo "$(date +%T) done"
