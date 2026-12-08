#!/usr/bin/env bash
# [브라우저 시연 · 위치 표시 수정] V5 복사본 + submit/r8_pose 패치 + 모의 로봇 서버 + sandbox를 켠 headless Chrome. V9t4/tools/run_browser.sh의 격리를 재사용한다.
# 새 network namespace(loopback만)·mount namespace(tmpfs /tmp, 임시 HOME, 개인 브라우저·키 폴더 가림), 현재 사용자 번호 유지, node 실행 전 추가 권한 제거.
# sandbox를 끄는 경로는 없다. 실패하면 실패로 남긴다. 공용 잠금, nice 19·4코어, 상한 5분, 파일을 지우지 않는다. 사용: tools/run_demo.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); REPO=$(dirname "$EXP"); V5="$EXP/d10_integ_v5_20261130_P4m1"; PATCH="$HERE/submit/r8_pose/reported_pose.patch"; V9="$EXP/d5_web_v3_20261129_V9t4"; OUT="$HERE/logs/$NAME"
MAP="$REPO/fleet_control/maps/limo_sim_map.yaml"
PW=${PLAYWRIGHT_DIR:-$HOME/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright-core}
NODE=$(command -v node) || exit 2
for f in "$MAP" "$PW/package.json" /usr/bin/google-chrome "$V9/tools/sandbox_probe.cjs" "$V9/tools/sandbox_watch.py" "$V5/webtests/test_d8_connected_flow.py" "$PATCH" "$HERE/rmf_core/mock_side.py"; do
  [ -r "$f" ] || { echo "STOP: 필요한 파일 없음 $f" >&2; exit 2; }
done
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
say "start $(date +%T)"
mkdir "$OUT/snap" "$OUT/code"
for s in candidate tests webtests; do cp -r --no-preserve=mode "$V5/$s" "$OUT/snap/$s"; done
(cd "$OUT/snap" && sha256sum -c "$HERE/submit/r8_pose/base_v5.sha256") > "$OUT/base_check.log" 2>&1 || { say "STOP: 패치 기준 파일이 다름"; exit 2; }
patch -p1 -F0 --no-backup-if-mismatch -d "$OUT/snap" < "$PATCH" > "$OUT/apply.log" 2>&1 || { say "STOP: 패치 적용 실패"; exit 2; }
cp --no-preserve=mode "$PATCH" "$OUT/applied.patch"
cp --no-preserve=mode "$HERE/browser/demo_server.py" "$HERE/browser/demo_flow.cjs" "$V9/tools/sandbox_probe.cjs" "$OUT/code/"
mkdir "$OUT/rmf_core"; cp --no-preserve=mode "$HERE/rmf_core/mock_side.py" "$OUT/rmf_core/"
(cd "$OUT/snap" && find candidate tests webtests -type f ! -path '*/__pycache__/*' ! -path 'candidate/central/runs/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/snap.sha256"
sha256sum "$OUT/code/"* "$OUT/rmf_core/mock_side.py" "$MAP" > "$OUT/inputs.sha256"
say "input snap.sha256=$(sha256sum "$OUT/snap.sha256" | cut -c1-12) playwright=$(grep -m1 '"version"' "$PW/package.json" | tr -dc '0-9.') $(/usr/bin/google-chrome --version)"
cat > "$OUT/inside.sh" <<'IN'
set -u
OUT=$1; MAP=$2; PW=$3; NODE=$4; W=/tmp/work
mount -t tmpfs tmpfs /tmp && mkdir -p /tmp/home $W && ip link set lo up || { echo "STOP NAMESPACE_SETUP_FAILED"; exit 67; }
for d in "$REAL_HOME/.config/google-chrome" "$REAL_HOME/.config/chromium" "$REAL_HOME/.pki" "$REAL_HOME/.ssh" "$REAL_HOME/.local/share/keyrings" "/run/user/$(id -u)"; do
  if [ -d "$d" ]; then mount -t tmpfs tmpfs "$d" || { echo "STOP HIDE_PRIVATE_DIR_FAILED"; exit 97; }; fi
done
echo "interfaces: $(ip -o link show | awk -F': ' '{print $2}' | tr '\n' ' ') routes: $(ip route | wc -l)"
CLEAN=(env -i PATH="$(dirname "$NODE"):/usr/bin:/bin" LANG=C.UTF-8 HOME=/tmp/home TMPDIR=/tmp PLAYWRIGHT_DIR="$PW" PYTHONDONTWRITEBYTECODE=1)
NOCAPS=(setpriv --inh-caps=-all --ambient-caps=-all)
"${CLEAN[@]}" "${NOCAPS[@]}" "$NODE" "$OUT/code/sandbox_probe.cjs" > "$OUT/probe.log" 2>&1 || { echo "STOP SANDBOX_LAUNCH_FAILED (sandbox를 끄지 않음)"; exit 69; }
echo "sandbox probe ok"
"${CLEAN[@]}" "${NOCAPS[@]}" python3 -s -B "$OUT/code/demo_server.py" "$OUT/snap" $W 18393 "$MAP" > "$OUT/server.log" 2>&1 &
SERVER=$!
for i in $(seq 1 150); do [ -f $W/ready.json ] && break; kill -0 $SERVER 2>/dev/null || break; sleep 0.2; done
if [ ! -f $W/ready.json ]; then echo "STOP SERVER_NOT_READY"; kill $SERVER 2>/dev/null; wait $SERVER; exit 68; fi
echo "server ready"
"${CLEAN[@]}" "${NOCAPS[@]}" timeout --kill-after=10 180 "$NODE" "$OUT/code/demo_flow.cjs" $W/ready.json "$OUT/screens" > "$OUT/flow.log" 2>&1
RC=$?
kill -TERM $SERVER 2>/dev/null; wait $SERVER
exit $RC
IN
# demo_server는 ../rmf_core의 모의 로봇을 읽는다(복사본 안에서).
python3 -I -B "$V9/tools/sandbox_watch.py" $$ "$OUT/sandbox_processes.tsv" "$OUT/sandbox_summary.json" 9>&- &
WATCH=$!
REAL_HOME="$HOME" nice -n 19 taskset -c 0-3 timeout --kill-after=10 260 unshare --map-current-user --net --mount --keep-caps \
  bash "$OUT/inside.sh" "$OUT" "$MAP" "$PW" "$NODE" > "$OUT/inside.log" 2>&1 9>&-
RC=$?
say "inside rc=$RC $(grep -E 'STOP|ok|ready' "$OUT/inside.log" | tr '\n' ' ')"
[ -f "$OUT/flow.log" ] && tee -a "$OUT/summary.txt" < "$OUT/flow.log"
sleep 1; say "leftover(demo server/test chrome): $(pgrep -fc -- "$OUT/code|playwright_chromiumdev_profile")"
say "end elapsed=$((SECONDS-START))s (모의 로봇·Edge·Nav2의 브라우저 시연. 실제 ROS·로봇 아님. sandbox 관찰: sandbox_summary.json)"
exit $RC
