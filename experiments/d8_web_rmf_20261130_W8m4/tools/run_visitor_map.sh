#!/usr/bin/env bash
# [D18 방문자 지도 화면 검증] guidemap/work 복사본 + 새 시험 데이터 + C103 기록 지도(복사본) + sandbox를 켠 headless Chrome.
# 새 network namespace(loopback만)·mount namespace(tmpfs /tmp, 임시 HOME, 개인 브라우저·키 폴더 가림). sandbox를 끄는 경로 없음.
# 공용 잠금, nice 19·4코어, 상한 5분, 파일을 지우지 않는다. 사용: tools/run_visitor_map.sh <새 실행 이름>
# 통합 지도 화면: D18_DM_DIR=<통합 폴더(map.yaml, map.pgm)> D18_FLOW=map_flow_dm.cjs
# 다른 저장 지도(예: Gazebo): D18_MAP_YAML=<지도.yaml>(같은 이름의 .pgm) D18_MAP_LABEL=<등록 이름> 을 준다. 원본은 복사만 한다.
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); REPO=$(dirname "$EXP"); V5="${D18_TREE:-$HERE/guidemap/work}"; V9="$EXP/d5_web_v3_20261129_V9t4"; OUT="$HERE/logs/$NAME"
MAP="$REPO/local_data/field_run_20261120_b1/data/map_store/bundles/c103_lounge_20261119_depthmem__959a701c0974__b1d63de6"
YAML=${D18_MAP_YAML:-$MAP/map.yaml}; PGM=${YAML%.yaml}.pgm; LABEL=${D18_MAP_LABEL:-c103_lounge_real_20261119}; FLOW=${D18_FLOW:-map_flow.cjs}; SERVER_PY=${D18_SERVER:-map_server.py}
PW=${PLAYWRIGHT_DIR:-$HOME/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright-core}
NODE=$(command -v node) || exit 2
for f in "$YAML" "$PGM" "$PW/package.json" /usr/bin/google-chrome "$V9/tools/sandbox_probe.cjs" "$V9/tools/sandbox_watch.py" "$V5/candidate/fleet_control/server/fleet_server/visitor_map.py"; do
  [ -r "$f" ] || { echo "STOP: 필요한 파일 없음 $f" >&2; exit 2; }
done
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -w "${D18_LOCK_WAIT:-1}" 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }   # 기본은 바로 포기, 지정하면 그만큼 대기
mkdir "$OUT" || exit 2
START=$SECONDS
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
say "start $(date +%T)"
mkdir "$OUT/snap" "$OUT/code"
cp -r --no-preserve=mode "$V5/candidate" "$OUT/snap/candidate"; mkdir "$OUT/map"; cp --no-preserve=mode "$PGM" "$OUT/map/map.pgm"; sed 's/^image:.*/image: map.pgm/' "$YAML" > "$OUT/map/map.yaml"
say "map source=${YAML#"$REPO/"} label=$LABEL"
cp --no-preserve=mode "$HERE/browser/map_server.py" "$HERE/browser/map_flow.cjs" "$V9/tools/sandbox_probe.cjs" "$OUT/code/"
(cd "$OUT/snap" && find candidate -type f ! -path '*/__pycache__/*' ! -path 'candidate/central/runs/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/snap.sha256"
if [ -n "${D18_DM_DIR:-}" ]; then mkdir "$OUT/dm"; cp --no-preserve=mode "$D18_DM_DIR/map.yaml" "$D18_DM_DIR/map.pgm" "$OUT/dm/"; cp --no-preserve=mode "$HERE/browser/$FLOW" "$OUT/code/"; fi
for g in "$(dirname "$YAML")"/graph.posegraph "$(dirname "$YAML")"/graph.data; do [ -r "$g" ] && cp --no-preserve=mode "$g" "$OUT/map/"; done
[ -f "$OUT/code/$FLOW" ] || cp --no-preserve=mode "$HERE/browser/$FLOW" "$OUT/code/"   # [D18] 기본이 아닌 흐름 파일도 복사
cp --no-preserve=mode "$HERE/browser/$SERVER_PY" "$OUT/code/server_under_test.py"
sha256sum "$OUT/code/"* "$OUT/map/"* > "$OUT/inputs.sha256"
say "input snap.sha256=$(sha256sum "$OUT/snap.sha256" | cut -c1-12) playwright=$(grep -m1 '"version"' "$PW/package.json" | tr -dc '0-9.') $(/usr/bin/google-chrome --version)"
cat > "$OUT/inside.sh" <<'IN'
set -u
OUT=$1; LABEL=$2; PW=$3; NODE=$4; FLOW=$5; W=/tmp/work
DMARG=(); [ -d "$OUT/dm" ] && DMARG=("$OUT/dm")
mount -t tmpfs tmpfs /tmp && mkdir -p /tmp/home $W && ip link set lo up || { echo "STOP NAMESPACE_SETUP_FAILED"; exit 67; }
for d in "$REAL_HOME/.config/google-chrome" "$REAL_HOME/.config/chromium" "$REAL_HOME/.pki" "$REAL_HOME/.ssh" "$REAL_HOME/.local/share/keyrings" "/run/user/$(id -u)"; do
  if [ -d "$d" ]; then mount -t tmpfs tmpfs "$d" || { echo "STOP HIDE_PRIVATE_DIR_FAILED"; exit 97; }; fi
done
echo "interfaces: $(ip -o link show | awk -F': ' '{print $2}' | tr '\n' ' ') routes: $(ip route | wc -l)"
CLEAN=(env -i PATH="$(dirname "$NODE"):/usr/bin:/bin" LANG=C.UTF-8 HOME=/tmp/home TMPDIR=/tmp PLAYWRIGHT_DIR="$PW" PYTHONDONTWRITEBYTECODE=1)
NOCAPS=(setpriv --inh-caps=-all --ambient-caps=-all)
"${CLEAN[@]}" "${NOCAPS[@]}" "$NODE" "$OUT/code/sandbox_probe.cjs" > "$OUT/probe.log" 2>&1 || { echo "STOP SANDBOX_LAUNCH_FAILED (sandbox를 끄지 않음)"; exit 69; }
echo "sandbox probe ok"
"${CLEAN[@]}" "${NOCAPS[@]}" python3 -s -B "$OUT/code/server_under_test.py" "$OUT/snap" $W 18393 "$OUT/map" "$LABEL" ${DMARG[@]+"${DMARG[@]}"} > "$OUT/server.log" 2>&1 &
SERVER=$!
for i in $(seq 1 150); do [ -f $W/ready.json ] && break; kill -0 $SERVER 2>/dev/null || break; sleep 0.2; done
if [ ! -f $W/ready.json ]; then echo "STOP SERVER_NOT_READY"; kill $SERVER 2>/dev/null; wait $SERVER; exit 68; fi
echo "server ready"
"${CLEAN[@]}" "${NOCAPS[@]}" timeout --kill-after=10 "${FLOW_TIMEOUT:-180}" "$NODE" "$OUT/code/$FLOW" $W/ready.json "$OUT/screens" > "$OUT/flow.log" 2>&1
RC=$?
kill -TERM $SERVER 2>/dev/null; wait $SERVER
exit $RC
IN
# guide_server는 ../rmf_core의 모의 로봇을 읽는다(복사본 안에서).
python3 -I -B "$V9/tools/sandbox_watch.py" $$ "$OUT/sandbox_processes.tsv" "$OUT/sandbox_summary.json" 9>&- &
WATCH=$!
REAL_HOME="$HOME" FLOW_TIMEOUT="${D18_FLOW_TIMEOUT:-180}" nice -n 19 taskset -c 0-3 timeout --kill-after=10 $(( ${D18_FLOW_TIMEOUT:-180} + 80 )) unshare --map-current-user --net --mount --keep-caps \
  bash "$OUT/inside.sh" "$OUT" "$LABEL" "$PW" "$NODE" "$FLOW" > "$OUT/inside.log" 2>&1 9>&-
RC=$?
say "inside rc=$RC $(grep -E 'STOP|ok|ready' "$OUT/inside.log" | tr '\n' ' ')"
[ -f "$OUT/flow.log" ] && tee -a "$OUT/summary.txt" < "$OUT/flow.log"
sleep 1; say "leftover(demo server/test chrome): $(pgrep -fc -- "$OUT/code|playwright_chromiumdev_profile")"
say "end elapsed=$((SECONDS-START))s (방문자 지도 화면 검증: 저장 지도 $LABEL·시험 데이터. 로봇·ROS·합성 승인 없음. sandbox 관찰: sandbox_summary.json)"
exit $RC
