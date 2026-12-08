#!/usr/bin/env bash
# G2 단위 회귀(ROS 노드·DDS 실행 없음). 첫 실패에서 중단. 사용: analysis/g2_run.sh <새 접두사> <다른 담당자의 자원 반환 기록 파일>
# 순서: 잠금·잔류 확인 → 기준선 해시 → 만료 arm 재현(수정 전 트리, 정해진 시험만 FAIL이어야 함) → run_unit_all(f8판 + arm 회귀)
#       → reg_unit_v3.sh → webtools/run_unit.sh → A1·A4 회귀(test_automap_v1) → G3·G4 실행기 대역 시험 → 필수 시험 누락 확인.
# 동결 기준선에서 직접 돌리지 않는다: tools/make_run_copy.sh로 만든 실행 사본 안에서 돌린다(기록은 실행 사본에만 쌓인다).
# 모든 시험은 비특권 이름공간(빈 네트워크 loopback만 + 새 tmpfs /tmp)에서 돌려 호스트 /tmp·네트워크에 닿지 않는다.
set -u
cd "$(dirname "$0")/.." || exit 2
I="$PWD"; P="${1:?접두사}"; RETURN="${2:?자원 반환 기록 파일}"; OUT="$I/logs/$P-g2"
LOCK="/tmp/d5-testbench-$(id -u).lock"
stop() { echo "G2_ABORTED step=$1 reason=$2 $(date +%T)" | tee -a "$OUT/summary.txt"; exit "${3:-1}"; }
[ -s "$RETURN" ] || { echo "resource return record not found: $RETURN" >&2; exit 30; }
mkdir "$OUT" || { echo "이미 있는 실행 이름: $P" >&2; exit 26; }
cp "$RETURN" "$OUT/resource_return.txt"
flock -n "$LOCK" true || stop preflight "bench lock busy" 27
busy="$(pgrep -af 'run_gazebo|run_a3|gzserver|ign gazebo|gz sim|run_vnet\.sh' | grep -v shell-snapshots || true)"
[ -z "$busy" ] || stop preflight "test processes alive: $busy" 28
sha256sum -c --quiet baseline/candidate.sha256 > "$OUT/baseline_before.log" 2>&1 || stop baseline "candidate hash mismatch" 22
sha256sum -c --quiet baseline/analysis.sha256 >> "$OUT/baseline_before.log" 2>&1 || stop baseline "analysis hash mismatch" 22
sha256sum -c --quiet baseline/ingest_binary.sha256 >> "$OUT/baseline_before.log" 2>&1 || stop baseline "ingest binary mismatch" 22
# 산출물 누락을 시험 전에 검사한다(2026-11-29 f7 smoke는 압축기 누락으로 시작하지 못했다).
(cd build_ingest && sha256sum -c --quiet ../baseline/ingest_outputs.sha256) >> "$OUT/baseline_before.log" 2>&1 || stop artifacts "receiver outputs missing or changed" 22
(cd build_edge/install && sha256sum -c --quiet ../../baseline/edge_install_f8_after.sha256) >> "$OUT/baseline_before.log" 2>&1 || stop artifacts "codec install missing or changed" 22
[ -f logs/arm_prefix_tree/tests/test_gate_arm_expiry.py ] || stop artifacts "arm prefix tree missing" 22
echo "G2_START $(date -Is)" >> "$OUT/summary.txt"
DIST="$I/../../../Capstone1_limo_distributed_20261126/capstone_ws/install/dist"
# iso <로그> <제한 s> <명령>: 공용 잠금을 잡고 격리 이름공간에서 실행. tmpfs 크기를 줄이지 않는다(판정기의 디스크 여유 하한 5 GB —
# 2026-11-29 u5a에서 256 MB로 줄여 s4c_gate 단위 시험이 종료 25로 실패했다).
iso() {
  local log="$1" limit="$2"; shift 2
  ( exec 9>>"$LOCK"; flock -n 9 || exit 27
    env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 \
      nice -n 10 timeout --kill-after=10 "$limit" unshare -rnm bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$I' && $*" 9>&- ) > "$OUT/$log" 2>&1
}
ROSDIST="set +u; source /opt/ros/humble/setup.bash; source '$DIST/setup.bash'; source '$I/build_close/install/local_setup.bash'; export PYTHONDONTWRITEBYTECODE=1;"   # [V3] close_session 메시지
# 1) 재현: 수정 전 게이트에서는 정확히 이 시험들이 실패해야 한다(다른 실패·전부 통과는 재현 불성립)
iso arm_prefix.log 120 "cd logs/arm_prefix_tree && python3 -s -B tests/test_gate_arm_expiry.py"; r=$?
got="$(grep -oE '^(FAIL|ERROR): test_[a-z_0-9]+' "$OUT/arm_prefix.log" | sort | tr '\n' ' ')"
want="FAIL: test_delayed_update_after_long_gap_is_rejected FAIL: test_expired_request_never_arms_later_and_no_motion_is_accepted FAIL: test_new_request_after_expiry_is_judged_from_its_own_time FAIL: test_recovery_just_after_deadline_is_rejected "
echo "arm_prefix rc=$r failed=[$got]" >> "$OUT/summary.txt"
[ "$r" = 1 ] && [ "$got" = "$want" ] || stop arm_prefix "defect not reproduced as expected" 40
# 2) 수정 후 arm 회귀
iso arm_fixed.log 120 "python3 -s -B tests/test_gate_arm_expiry.py"; r=$?
echo "arm_fixed rc=$r $(grep -E '^Ran |^OK|^FAILED' "$OUT/arm_fixed.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop arm_fixed "rc=$r" 41
# 3) 전체 단위(f8판 + arm). run_unit_all은 안에서 보존 시험을 다시 격리한다. C++ 결과는 f8 빌드의 ctest 기록(원본 해시 동일)이다.
iso run_unit_all.log 900 "python3 -s -B tests/run_unit_all.py"; r=$?
echo "run_unit_all rc=$r $(grep -E '^UNIT_ALL|ctest result' "$OUT/run_unit_all.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
[ "$r" = 0 ] && grep -q '^UNIT_ALL=OK' "$OUT/run_unit_all.log" || stop run_unit_all "rc=$r" 42
# 4) 결속·Agent 연결·Gate 하트비트·보존(자체 잠금·격리)
analysis/reg_unit_v3.sh "$P-reg-unit" > "$OUT/reg_unit_v3.log" 2>&1; r=$?
cat "logs/$P-reg-unit/summary.txt" >> "$OUT/summary.txt" 2>/dev/null
echo "reg_unit_v3 rc=$r" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop reg_unit_v3 "rc=$r" 43
# 5) 웹·Fleet·RMF 어댑터·게이트 연동 Mock(자체 잠금·격리). 이 실행기는 항목 실패에도 0으로 끝날 수 있어 summary를 직접 본다.
webtools/run_unit.sh "$P-web-unit" > "$OUT/web_unit.log" 2>&1; r=$?
cat "logs/$P-web-unit/summary.txt" >> "$OUT/summary.txt" 2>/dev/null
n="$(grep -c ' rc=' "logs/$P-web-unit/summary.txt" 2>/dev/null)"; bad="$(grep ' rc=' "logs/$P-web-unit/summary.txt" 2>/dev/null | grep -vc ' rc=0 ')"
echo "web_unit rc=$r items=$n nonzero=$bad" >> "$OUT/summary.txt"
[ "$r" = 0 ] && [ "${n:-0}" -gt 0 ] && [ "${bad:-1}" = 0 ] || stop web_unit "items=$n nonzero=$bad rc=$r" 44
# 6) A1·A4 회귀(Claude-05 시험, P1 파일은 K5m3에서 읽기만)
iso automap.log 300 "$ROSDIST python3 -s -B tests/test_automap_v1.py"; r=$?
echo "automap rc=$r $(grep -E '^Ran |^OK|^FAILED' "$OUT/automap.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop automap "rc=$r" 45
# 7) G3·G4 순서 실행기의 대역 시험(전용 PID 이름공간: 공용 잠금 경로·프로세스 목록에 닿지 않는다)
( exec 9>>"$LOCK"; flock -n 9 || exit 27
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 10 timeout --kill-after=10 300 \
    unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$I' && D5_ISOLATED=1 python3 -s -B tests/test_g3g4_run.py" 9>&- ) > "$OUT/g3g4_test.log" 2>&1; r=$?
echo "g3g4_test rc=$r $(grep -E '^Ran |^OK|^FAILED' "$OUT/g3g4_test.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop g3g4_test "rc=$r" 46
# 7-2) 결함 주입 시험(실제 실행기·관측·판정·자원 확인). 실제 프로세스를 띄우므로 /tmp와 /dev/shm 모두 전용 tmpfs다.
( exec 9>>"$LOCK"; flock -n 9 || exit 27
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 10 timeout --kill-after=10 400 \
    unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && cd '$I' && D5_ISOLATED=1 python3 -s -B tests/test_g3g4_inject.py && D5_ISOLATED=1 python3 -s -B tests/test_proc_watch_reuse.py" 9>&- ) > "$OUT/g3g4_inject.log" 2>&1; r=$?
echo "g3g4_inject rc=$r $(grep -E '^Ran |^OK|^FAILED' "$OUT/g3g4_inject.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop g3g4_inject "rc=$r" 48
# 7-3) [V3] 수명 정책(분류 + 가짜 프로세스 결함 주입, launch 관리자만 사용·ROS 통신 없음)과 지도 체크포인트 fix1 단위
( exec 9>>"$LOCK"; flock -n 9 || exit 27
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 10 timeout --kill-after=10 400 \
    unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $ROSDIST cd '$I' && D5_ISOLATED=1 python3 -W ignore::ResourceWarning -s -B tests/test_lifecycle_policy.py && D5_ISOLATED=1 python3 -s -B tests/test_wait_for_tf.py" 9>&- ) > "$OUT/lifecycle.log" 2>&1; r=$?
echo "lifecycle rc=$r $(grep -E '^Ran |^OK|^FAILED' "$OUT/lifecycle.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop lifecycle "rc=$r" 50
iso map_checkpoint.log 300 "$ROSDIST python3 -s -B tests/test_map_checkpoint.py && python3 -s -B tests/test_node_attrs.py candidate"; r=$?
echo "map_checkpoint rc=$r $(grep -E '^Ran |^OK|^FAILED' "$OUT/map_checkpoint.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop map_checkpoint "rc=$r" 51
# 8) 필수 시험이 모두 실제로 실행됐는가(0건·건너뜀·기록 누락은 실패)
python3 -I -B analysis/g2_coverage.py "$I" "$P" > "$OUT/coverage.txt" 2>&1; r=$?
tail -1 "$OUT/coverage.txt" >> "$OUT/summary.txt"
[ "$r" = 0 ] || stop coverage "required test missing or skipped" 47
sha256sum -c --quiet baseline/candidate.sha256 > "$OUT/baseline_after.log" 2>&1 && sha256sum -c --quiet baseline/analysis.sha256 >> "$OUT/baseline_after.log" 2>&1 || stop baseline "hash changed during G2" 22
echo "G2_DONE all steps passed $(date -Is)" | tee -a "$OUT/summary.txt"
