#!/usr/bin/env bash
# [v6s2] 후보 가상망 시험: 끔(=v6h 동작) 회귀, 켠 상태 회귀, 정체(실차 정지 잡음)·회전 걸림 종단. 격리 환경만(LIMO·모터·호스트 NIC 없음).
# 공용 잠금은 시험마다 잡고 놓는다. 잠금 때문에 시작 못 하면(75) 새 run_id. 사용: run_vnet_v6s2.sh <새 태그> <묶음 이름...>
set -u
TAG=${1:?태그}; shift; ROOT=$(cd "$(dirname "$0")/../.." && pwd); REPO=$(cd "$ROOT/../.." && pwd)
OUT="$ROOT/integ/logs/$TAG"; L="/tmp/d5-testbench-$(id -u).lock"; mkdir -p "$OUT"; cd "$ROOT" || exit 2
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }
vnet() {   # vnet <이름> <시나리오> [환경...]
  local name=$1 scen=$2 id rc=75 k; shift 2
  for k in $(seq 1 80); do
    ( exec 7>>"$L"; flock -w 900 7 ) || continue
    id=${TAG}_$name; [ $k = 1 ] || id=${id}_$k
    env "$@" timeout 1200 tests/vnet/run_vnet.sh "$id" "$scen" > "$OUT/$id.log" 2>&1; rc=$?
    [ $rc = 75 ] || break; sleep 5
  done
  say "vnet $id scen=$scen rc=$rc $(grep -E 'LEAK_CHECK|RAW_PRESERVE' "$OUT/$id.log" | cut -c1-40 | tr '\n' ' ') PASS=$(grep -c '^\[PASS\]' runs/$id/driver.log 2>/dev/null) FAIL=$(grep -c '^\[FAIL\]' runs/$id/driver.log 2>/dev/null)"
  grep -E '^\[FAIL\]|Traceback' "runs/$id/driver.log" 2>/dev/null | cut -c1-250 | tee -a "$OUT/summary.txt"
  if grep -q 'RAW_PRESERVE=SKIPPED_LOCK' "$OUT/$id.log"; then
    ( exec 8>>"$L"; flock -w 900 8 && nice -n 10 python3 -I -B tests/vnet/preserve_raw.py "runs/$id" \
        "$REPO/local_data/raw_results/d5_vnet_raw/$(basename "$ROOT")" --repo "$REPO" --test-rc "$rc" --keep 2>&1 | tee -a "runs/$id/runner.log" | tail -1 )
  fi
}
FIX="D5_MOCK_BASE_Z=0.15 D5_MOCK_LASER_Z=-0.034 D5_MOCK_CAMERA_Z=0.04"
NOISE="D5_MOCK_LIDAR_NOISE=$ROOT/fixtures/stall/lidar_static_noise_f5_190834.csv"
ZERO="D5_MOCK_LIDAR_NOISE=$ROOT/fixtures/stall/lidar_zero_noise.csv"
V3="D5_STALL_WINDOW=0.8 D5_STALL_DISP=1.5"
V4="D5_STALL_WINDOW=0.8 D5_STALL_DISP=1.5 D5_STALL_ROT=0.3 D5_STALL_ASSESS=1 D5_MOCK_IMU=1"
TA="D5_CLOCK_REPROVE=10 D5_WHEEL_STATIONARY=1 D5_TA_B1=1 D5_REAL_CAMERA=1 D5_RUN_LIMIT_S=900"
for item in "$@"; do
  case $item in
    func_off) vnet func_off func $FIX;;
    func_v3) vnet func_v3 func $FIX $V3 $NOISE;;
    func_v4) vnet func_v4 func $FIX $V4 $NOISE D5_SEC=1;;
    stall_v3) for k in 1 2 3; do vnet stall_v3_noise$k i1_stallwin $NOISE D5_MOCK_NOISE_START=$((k * 1500)) D5_STALLWIN_RESET=1 D5_SEC=1 $V3; done;;
    rot_on) vnet rot_on i1_stallrot D5_NAV_PROFILE=o6 D5_SEC=1 $V4 $ZERO;;
    rot_ctl) vnet rot_ctl i1_stallrot D5_NAV_PROFILE=o6 D5_SEC=1 $V3 D5_MOCK_IMU=1 D5_STALLROT_EXPECT=0 $ZERO;;
    vsave_v3) vnet vsave_v3 vsave $FIX $V3;;
    vsave_v4) vnet vsave_v4 vsave $FIX $V4 D5_SEC=1;;
    ta_v3) vnet ta_v3 ta $TA $V3;;
    ta_v4) vnet ta_v4 ta $TA $V4;;
    scancm_v3) vnet scancm_v3 scancm $FIX D5_EXPECT_LIDAR=1 $V3;;
    *) say "알 수 없는 묶음 $item";;
  esac
done
say DONE
