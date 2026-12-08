#!/usr/bin/env bash
# (v2: 보존 도구 예외를 시험 계약(시나리오)으로 바꾼 diff·시험을 쓴다. 그 밖은 reg_make_copy.sh와 같다.)
# 서버 결속 수정의 회귀 사본 만들기. I-1 통합 사본(f4+웹)은 읽기만 하고, experiments/ 바로 아래의 **새** 폴더에
# 사본 + 제품 수정 diff + 시험 장치 diff + 시험을 만든다. 보존 도구 변경은 별도 승인이므로 네 번째 인자 preserve를 줄 때만 얹는다.
# 사용: reg_make_copy.sh <기준 사본(d5_i1_int_...)> <새 폴더(d5_wd_reg_run_...)> product [preserve]
# 입력 해시가 하나라도 다르면 아무것도 만들지 않는다. 삭제 명령은 없다.
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd); EXPS=$(cd "$HERE/.." && pwd)
BASE="$EXPS/${1:?기준 사본}"; NAME="${2:?새 폴더}"; DEST="$EXPS/$NAME"
[ "${3:-}" = product ] || { echo "세 번째 인자 product(제품 수정 적용 승인)가 필요함" >&2; exit 2; }
PRESERVE="${4:-}"; [ -z "$PRESERVE" ] || [ "$PRESERVE" = preserve ] || { echo "네 번째 인자는 preserve만" >&2; exit 2; }
case "$NAME" in d5_wd_reg_run_*) ;; *) echo "새 폴더 이름은 d5_wd_reg_run_ 로 시작해야 함" >&2; exit 2;; esac
[ ! -e "$DEST" ] || { echo "이미 있음(덮어쓰기 금지): $DEST" >&2; exit 3; }
DIAG="$EXPS/d5_wd_diag_prep_20261129_N3p8"
echo "[1] 입력 확인"
(cd "$HERE" && sha256sum -c --quiet SHA256SUMS && sha256sum -c --quiet SHA256SUMS_v2)
(cd "$DIAG" && sha256sum -c --quiet SHA256SUMS)
(cd "$DIAG" && printf '%s  %s\n' 2a841819b560983bfc5df4492a27db2eed133f49309389bfa5c45b79e2763dc8 patches/proposed_idle_goal_fix.patch | sha256sum -c --quiet)
(cd "$BASE" && sha256sum -c --quiet baseline/i1_inputs.sha256)
echo "[2] 사본(실행 산출물·기록 제외)"
mkdir "$DEST"
tar -C "$BASE" --exclude=__pycache__ --exclude=candidate/central/runs -cf - candidate tests security tools build_edge analysis | tar -C "$DEST" -xf -
mkdir -p "$DEST/baseline" "$DEST/runs" "$DEST/logs" "$DEST/candidate/central/runs"
cp "$BASE/baseline/i1_inputs.sha256" "$DEST/baseline/base.sha256"
echo "[3] 패치와 시험"
P="patch -d $DEST -p1 --no-backup-if-mismatch -i"
$P "$HERE/patches/product_wd_server_binding_v2.patch"
$P "$HERE/patches/regress_harness.patch"
[ "$PRESERVE" = preserve ] && $P "$HERE/patches/preserve_evidence_rules_v2.patch"
cp "$DIAG/tests/i1d_scenario.py" "$DEST/tests/vnet/"
$P "$DIAG/patches/proposed_idle_goal_fix.patch"                     # idle 목표 선택(시험 코드) 수정
cp "$HERE/tests/i1r_scenario.py" "$DEST/tests/vnet/"
cp "$HERE/tests/test_wd_binding.py" "$DEST/tests/"
[ "$PRESERVE" = preserve ] && cp "$HERE/tests/test_preserve_rules_v2.py" "$DEST/tests/test_preserve_rules.py"
cp "$HERE/tools/reg_vrun.sh" "$HERE/tools/reg_unit.sh" "$DIAG/tools/diag_timeline.py" "$DEST/analysis/"
echo "[4] 결과 확인"
[ -z "$(find "$DEST" -name '*.rej' -o -name '*.orig')" ] || { echo "거부 조각이 남음" >&2; exit 4; }
changed=$( (cd "$DEST" && grep -E '  (candidate|tests|security|tools|build_edge|analysis)/' baseline/base.sha256 | sha256sum -c --quiet 2>/dev/null || true) | sed -E 's/: .*//' | LC_ALL=C sort | tr '\n' ' ')
want="candidate/edge_link/edge_watchdog_relay.py candidate/gate/watchdog_bridge.py tests/vnet/driver.py tests/vnet/local_side.sh tests/vnet/wd_observer.py "
[ "$PRESERVE" = preserve ] && want="analysis/verify_raw.py $want""tests/vnet/preserve_raw.py "
want=$(printf '%s' "$want" | tr ' ' '\n' | grep . | LC_ALL=C sort | tr '\n' ' ')
echo "달라진 파일: $changed"
[ "$changed" = "$want" ] || { echo "예상 밖의 차이: 중단(기대: $want)" >&2; exit 5; }
(cd "$DEST" && find candidate tests security tools build_edge analysis -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$DEST/baseline/reg_inputs.sha256"
echo "OK $DEST 보존도구변경=${PRESERVE:-no} 입력 해시 $(sha256sum "$DEST/baseline/reg_inputs.sha256" | cut -c1-16) ($(wc -l < "$DEST/baseline/reg_inputs.sha256")개)"
