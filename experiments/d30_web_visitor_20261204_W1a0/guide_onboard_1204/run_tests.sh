#!/usr/bin/env bash
# [격리] d30 웹 후보를 회귀 시험한다. 저장소의 기존 시험 + 후보의 새 시험을 임시 사본에서 실행한다(원본은 읽기만).
# 사용: ./run_tests.sh <새 실행 이름> [시험 파일 ...]
set -u
H="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$H/../../.." && pwd)"; RUN="$H/runs/$1"; shift
mkdir -p "$H/runs"; mkdir "$RUN" || exit 2
T="$(mktemp -d)"; mkdir -p "$T/fleet_control"
cp -r "$H/app/fleet_control/server" "$H/app/fleet_control/agent" "$H/app/fleet_control/scripts" "$H/app/fleet_control/tools" "$T/fleet_control/"
cp -r "$ROOT/fleet_control/tests" "$T/fleet_control/tests"
[ -d "$ROOT/fleet_control/docs" ] && cp -r "$ROOT/fleet_control/docs" "$T/fleet_control/docs"
cp "$H"/app/fleet_control/tests/* "$T/fleet_control/tests/"
ln -s "$ROOT/capstone_ws" "$T/capstone_ws"
export CAPSTONE45_SNAPSHOT="$T"
cd "$T/fleet_control/tests" || exit 2
if [ $# -eq 0 ]; then
  set -- test_phase5_guide.py test_qr_encode.py test_phase45_qr_libzbar_20261121.py test_floorplans.py test_auth_reload.py \
    test_map_registry.py test_map_registry_atomicity.py test_map_registry_http_e2e.py test_map_registry_http_upload.py \
    test_map_registry_phase2b.py test_registry_authoring_api.py test_slam_upload_auth.py
  for f in "$H"/app/fleet_control/tests/test_*.py; do [ "$(basename "$f")" = test_floorplans.py ] || set -- "$@" "$(basename "$f")"; done
fi
for t in "$@"; do
  PYTHONPATH="$T/fleet_control/server:$T/fleet_control/agent/limo_robot_agent:$T/fleet_control/tools" \
    timeout 300 /usr/bin/python3 -s -B "$t" > "$RUN/$t.log" 2>&1
  rc=$?
  echo "$t rc=$rc $(grep -E '^Ran [0-9]+' "$RUN/$t.log" | tail -1) $(tail -1 "$RUN/$t.log")" | tee -a "$RUN/summary.txt"
done
echo "임시 사본: $T"
