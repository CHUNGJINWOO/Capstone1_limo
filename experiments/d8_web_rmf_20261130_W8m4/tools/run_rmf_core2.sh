#!/usr/bin/env bash
# [Open-RMF 격리 시험 2차] run_rmf_core.sh와 같고, V4 복사본에 어댑터 패치(submit/r7_rmf_idle: 유휴 대기 이동 끄기)을 적용하고, 완료·취소 뒤 정지 관찰과 다음 작업을 더한 rmf_side2.py를 실행한다.
# 아래는 1차 설명. V4 복사본으로 실제 RMF core·어댑터와 모의 로봇 쪽(분산 서버+게이트 코어)을 격리 namespace에서 한 번 실행한다.
# 새 net·IPC·PID·mount namespace, 전용 /tmp·/dev/shm, lo multicast는 그 안에서만. multicast를 켜지 못하면 우회하지 않고 중단한다.
# 설치·전역 설정 변경 없음(~/rmf_isolated 읽기만). 토큰 파일은 namespace의 /tmp에만 만들고 로그로 복사하지 않는다.
# 공용 잠금, 전체 상한 5분, 파일을 지우지 않는다. 사용: tools/run_rmf_core.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); REPO=$(dirname "$EXP"); V4="$EXP/d9_integ_v4_20261130_J3r8"; OUT="$HERE/logs/$NAME"
MAP="$REPO/fleet_control/maps/limo_sim_map.yaml"; ENVSH=/home/USER_NAME/rmf_isolated/env.sh
for f in "$MAP" "${MAP%.yaml}.pgm" "$ENVSH" /opt/ros/humble/setup.bash "$V4/webtests/test_d8_connected_flow.py" "$HERE/rmf_core/mock_side.py" "$HERE/rmf_core/rmf_side2.py"; do
  [ -r "$f" ] || { echo "STOP: 필요한 파일 없음 $f" >&2; exit 2; }
done
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
say "start $(date +%T)"
mkdir "$OUT/snap" "$OUT/code" "$OUT/work"
for s in candidate tests webtests; do cp -r --no-preserve=mode "$V4/$s" "$OUT/snap/$s"; done
cp --no-preserve=mode "$HERE/rmf_core/mock_side.py" "$HERE/rmf_core/rmf_side2.py" "$OUT/code/"
P="$HERE/submit/r7_rmf_idle"
(cd "$OUT/snap" && sha256sum -c --quiet "$P/base_v4.sha256" && patch -p1 --fuzz=0 --no-backup-if-mismatch -i "$P/adapter_idle_v2.patch") > "$OUT/apply.log" 2>&1 || { say "STOP: 어댑터 패치 적용 실패(V4 기준 다름)"; exit 2; }
sha256sum "$P/adapter_idle_v2.patch" > "$OUT/patches.sha256"
(cd "$OUT/snap" && find candidate tests webtests -type f ! -path '*/__pycache__/*' ! -path 'candidate/central/runs/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/snap.sha256"
sha256sum "$OUT/code/"*.py "$MAP" "${MAP%.yaml}.pgm" "$ENVSH" > "$OUT/inputs.sha256"
say "input snap.sha256=$(sha256sum "$OUT/snap.sha256" | cut -c1-12) code=$(cat "$OUT/code/"*.py | sha256sum | cut -c1-12)"
cat > "$OUT/inside.sh" <<'IN'
set -u
OUT=$1; MAP=$2; ENVSH=$3; W=/tmp/work
mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm || { echo "STOP NAMESPACE_MOUNT_FAILED"; exit 67; }
ip link set lo up && ip link set lo multicast on && ip route add 224.0.0.0/4 dev lo || { echo "STOP MULTICAST_UNAVAILABLE"; exit 66; }
ip -o link show lo
mkdir -p $W
CLEAN=(env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8)
"${CLEAN[@]}" nice -n 10 python3 -s -B "$OUT/code/mock_side.py" "$OUT/snap" $W 18391 "$MAP" > "$OUT/mock.log" 2>&1 &
MOCK=$!
for i in $(seq 1 150); do [ -f $W/ready.json ] && break; kill -0 $MOCK 2>/dev/null || break; sleep 0.2; done
if [ ! -f $W/ready.json ]; then echo "STOP MOCK_NOT_READY"; kill $MOCK 2>/dev/null; wait $MOCK; exit 68; fi
echo "mock side ready"
"${CLEAN[@]}" ROS_DOMAIN_ID=151 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/roslog bash -c \
  "source /opt/ros/humble/setup.bash && source '$ENVSH' && exec nice -n 10 timeout --kill-after=10 220 python3 -B '$OUT/code/rmf_side2.py' '$OUT/snap' $W '$MAP'" > "$OUT/rmf.log" 2>&1
RC=$?
kill -TERM $MOCK 2>/dev/null; wait $MOCK
# 로그와 결과만 보존한다(토큰이 있는 auth 폴더는 복사하지 않는다).
cp $W/*.log $W/ready.json $W/rmf_result.json $W/fleet.rmf-test.json $W/rmf_api_stream.jsonl "$OUT/work/" 2>/dev/null
exit $RC
IN
timeout --kill-after=10 270 unshare -rnmpfi --mount-proc taskset -c 0-3 bash "$OUT/inside.sh" "$OUT" "$MAP" "$ENVSH" > "$OUT/inside.log" 2>&1 9>&-
RC=$?
say "inside rc=$RC $(grep -E 'STOP|mock side ready' "$OUT/inside.log" | tr '\n' ' ')"
[ -f "$OUT/rmf.log" ] && grep -E '\[(PASS|FAIL)\]|RESULT' "$OUT/rmf.log" | tee -a "$OUT/summary.txt"
say "end elapsed=$((SECONDS-START))s (모의 로봇을 사용한 Open-RMF 시험. 실제 로봇·Nav2·Gazebo 아님)"
exit $RC
