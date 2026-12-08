#!/usr/bin/env bash
# [격리] 병합 사본의 단위·서버 거부 시험 + d30 웹 회귀. 임시 사본에서 실행(원본은 읽기만). 사용: run_unit.sh <새 실행 이름>
set -u
H="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$H/../../.." && pwd)"; RUN="$H/runs/$1"
mkdir "$RUN" || exit 2
T="$(mktemp -d SCRATCH_DIR)"; mkdir -p "$T/fleet_control"
cp -r "$H/app/fleet_control/server" "$H/app/fleet_control/agent" "$H/app/fleet_control/scripts" "$H/app/fleet_control/tools" "$T/fleet_control/"
cp -r "$ROOT/fleet_control/tests" "$T/fleet_control/tests"
[ -d "$ROOT/fleet_control/docs" ] && cp -r "$ROOT/fleet_control/docs" "$T/fleet_control/docs"
cp "$H"/app/fleet_control/tests/* "$H"/tests/test_recovery_check.py "$H"/tests/test_agent_guard.py "$H"/tests/test_panel_logic.js "$T/fleet_control/tests/"
ln -s "$ROOT/capstone_ws" "$T/capstone_ws"
(cd "$H" && find app bundle/localization bundle/safety tests tools -type f ! -path '*__pycache__*' | sort | xargs sha256sum) > "$RUN/code.sha256"
export CAPSTONE45_SNAPSHOT="$T" PYTHONDONTWRITEBYTECODE=1
set +u; source /opt/ros/humble/setup.bash; set -u
cd "$T/fleet_control/tests" || exit 2
P="$T/fleet_control/server:$T/fleet_control/agent/limo_robot_agent:$T/fleet_control/tools:$PYTHONPATH"
for t in test_recovery_check.py test_agent_guard.py test_phase5_guide.py test_qr_encode.py test_phase45_qr_libzbar_20261121.py test_floorplans.py test_visitor_gateway.py test_web_ui_logic.py \
         test_auth_reload.py test_map_registry.py test_map_registry_atomicity.py test_map_registry_http_e2e.py test_map_registry_http_upload.py test_map_registry_phase2b.py test_registry_authoring_api.py test_slam_upload_auth.py; do
  [ -f "$t" ] || { echo "$t MISSING" | tee -a "$RUN/summary.txt"; continue; }
  PYTHONPATH="$P" timeout 300 nice -n 10 /usr/bin/python3 -s -B "$t" > "$RUN/$t.log" 2>&1
  echo "$t rc=$? $(grep -E '^Ran [0-9]+' "$RUN/$t.log" | tail -1) $(tail -1 "$RUN/$t.log")" | tee -a "$RUN/summary.txt"
done
PYTHONPATH="$P" timeout 600 nice -n 10 /usr/bin/python3 -s -B "$H/tests/test_verify.py" > "$RUN/test_verify.py.log" 2>&1
echo "test_verify.py rc=$? $(grep -E '^Ran [0-9]+' "$RUN/test_verify.py.log" | tail -1) $(tail -1 "$RUN/test_verify.py.log")" | tee -a "$RUN/summary.txt"
node test_panel_logic.js > "$RUN/test_panel_logic.log" 2>&1; echo "test_panel_logic.js rc=$? $(tail -1 "$RUN/test_panel_logic.log")" | tee -a "$RUN/summary.txt"
echo "임시 사본: $T"
