#!/usr/bin/env bash
# I-1 통합 사본 만들기. 기준 후보는 읽기만 하고, experiments/ 바로 아래의 **새** 폴더에 사본 + 웹 통합 패치 + 게이트 병합 + 시험 장치 diff를 만든다.
# 사용: i1_make_copy.sh <기준 실험 폴더 이름> <기준 해시 목록(그 폴더 안 상대 경로)> <새 폴더 이름 d5_i1_int_...>
# 예(f4): i1_make_copy.sh d5_p0fix_v1_20261129_M3t7 baseline/candidate_f4.sha256 d5_i1_int_20261129_f4
# 시계 해결본에는 앞의 두 인자만 바꾼다. 입력 해시가 하나라도 다르면 아무것도 만들지 않는다. 삭제 명령은 없다.
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd); EXPS=$(cd "$HERE/.." && pwd)
BASE="$EXPS/${1:?기준 폴더}"; LIST="$BASE/${2:?기준 해시 목록}"; NAME="${3:?새 폴더 이름}"; DEST="$EXPS/$NAME"
case "$NAME" in d5_i1_int_*) ;; *) echo "새 폴더 이름은 d5_i1_int_ 로 시작해야 함" >&2; exit 2;; esac
[ ! -e "$DEST" ] || { echo "이미 있음(덮어쓰기 금지): $DEST" >&2; exit 3; }
V="$EXPS/d5_web_v3_20261129_V9t4"
WEB="$V/patches/web_integration_fleet_control_b04.patch"
GATE="$EXPS/d5_p0fix_v1_20261129_M3t7/proposed/web_gate_merge.patch"
echo "[1] 동결 입력 확인"
(cd "$HERE" && sha256sum -c --quiet SHA256SUMS)                         # 이 준비 폴더의 도구·시나리오·diff
(cd "$EXPS" && sha256sum -c --quiet "$HERE/baseline/frozen_b04.sha256")  # b04 웹 후보·패치·브라우저 기록
printf '%s  %s\n' c807e590b3c72db7bb430dd7cd1c516891ddff4173b7e53aa67b22cad5bdaf3e "$WEB" \
                  fb4715abbdefceda92e103e21fc0f25317a2ec91cb0bd5b87b68ad3a49402e43 "$GATE" | sha256sum -c --quiet
echo "[2] 기준 확인: $BASE ($(sha256sum "$LIST" | cut -c1-16))"
(cd "$BASE" && grep -v ' candidate/central/runs/' "$LIST" | sha256sum -c --quiet)
echo "[3] 사본(실행 산출물 제외)"
mkdir "$DEST"
tar -C "$BASE" --exclude=__pycache__ --exclude=candidate/central/runs -cf - candidate tests security tools build_edge | tar -C "$DEST" -xf -
mkdir -p "$DEST/analysis" "$DEST/baseline" "$DEST/runs" "$DEST/logs" "$DEST/candidate/central/runs" "$DEST/webtools"
cp "$BASE/analysis/vrun.sh" "$BASE/analysis/verify_raw.py" "$DEST/analysis/"
cp "$LIST" "$DEST/baseline/base.sha256"
echo "[4] 패치(거부 조각이 있으면 중단)"
for p in "$WEB" "$GATE" "$HERE/patches/i1_harness.patch"; do patch -d "$DEST" -p1 --no-backup-if-mismatch -i "$p"; done
cp "$HERE/tests/i1_scenario.py" "$DEST/tests/vnet/"
cp "$HERE/tools/i1_vrun.sh" "$HERE/tools/i1_report.py" "$HERE/tools/i1_ui_logic_check.cjs" "$DEST/analysis/"
tar -C "$V" --exclude=__pycache__ -cf - webtests | tar -C "$DEST" -xf -
cp "$V/tools/run_unit.sh" "$DEST/webtools/run_unit.sh"
echo "[5] 결과 확인"
[ -z "$(find "$DEST" -name '*.rej' -o -name '*.orig')" ] || { echo "거부 조각이 남음" >&2; exit 4; }
diff -rq -x __pycache__ -x build "$V/candidate/fleet_control" "$DEST/candidate/fleet_control" || { echo "fleet_control이 b04 시험 대상과 다름: 중단" >&2; exit 5; }
echo "fleet_control = b04 시험 대상"
sha256sum "$DEST/candidate/gate/goal_gate_core.py" "$DEST/candidate/gate/safety_profile.py"
(cd "$DEST" && find candidate tests security tools build_edge webtests webtools analysis -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$DEST/baseline/i1_inputs.sha256"
echo "OK $DEST 입력 해시 $(sha256sum "$DEST/baseline/i1_inputs.sha256" | cut -c1-16) ($(wc -l < "$DEST/baseline/i1_inputs.sha256")개)"
