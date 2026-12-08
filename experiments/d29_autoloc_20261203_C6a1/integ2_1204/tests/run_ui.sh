#!/usr/bin/env bash
# [격리 아님: 루프백 전용] 헤드리스 Chrome 화면 확인. 임시 사본에서 실행. 사용: run_ui.sh <새 실행 이름>
set -u
H="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$H/../../.." && pwd)"; RUN="$H/runs/$1"
mkdir "$RUN" || exit 2
T="$(mktemp -d SCRATCH_DIR)"; mkdir -p "$T/fleet_control"
cp -r "$H/app/fleet_control/server" "$H/app/fleet_control/agent" "$H/app/fleet_control/scripts" "$H/app/fleet_control/tools" "$T/fleet_control/"
cp -r "$ROOT/fleet_control/tests" "$T/fleet_control/tests"; cp "$H"/app/fleet_control/tests/* "$H"/tests/test_recovery_check.py "$T/fleet_control/tests/"
ln -s "$ROOT/capstone_ws" "$T/capstone_ws"
(cd "$H" && find app tests -type f ! -path '*__pycache__*' | sort | xargs sha256sum) > "$RUN/code.sha256"
export CAPSTONE45_SNAPSHOT="$T" PYTHONDONTWRITEBYTECODE=1
cd "$T/fleet_control/tests" || exit 2
TMPDIR="$T" PYTHONPATH="$T/fleet_control/server:$T/fleet_control/tests:$T/fleet_control/tools" timeout 300 nice -n 10 /usr/bin/python3 -B "$H/tests/verify_recovery_ui.py" "$1" 2>&1 | grep -v '^gateway ' | tee "$RUN/ui.log"
