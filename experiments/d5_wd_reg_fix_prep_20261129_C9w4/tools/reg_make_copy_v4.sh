#!/usr/bin/env bash
# (v4: 승인 추가 조건을 반영한 diff·시험 v2를 쓴다. 그 밖은 reg_make_copy_v3.sh와 같다.)
# repeat 실패 수정 뒤의 재시험 사본 만들기. 실행했던 회귀 사본(d5_wd_reg_run_20261129_B4k7)과 I-1 사본은 읽기만 하고,
# experiments/ 바로 아래의 **새** 폴더에 사본 + 수정 diff 2개 + 새 단위 시험 + 웹 단위 시험 묶음을 만든다.
# 사용: reg_make_copy_v3.sh <새 폴더 이름 d5_wd_reg_run_...> apply        (입력이 하나라도 다르면 아무것도 만들지 않는다. 삭제 명령 없음)
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd); EXPS=$(cd "$HERE/.." && pwd)
NAME="${1:?새 폴더 이름}"; [ "${2:-}" = apply ] || { echo "두 번째 인자 apply(수정 diff 적용 승인)가 필요함" >&2; exit 2; }
BASE="$EXPS/d5_wd_reg_run_20261129_B4k7"; WEB="$EXPS/d5_i1_int_20261129_f4"; DEST="$EXPS/$NAME"
case "$NAME" in d5_wd_reg_run_*) ;; *) echo "새 폴더 이름은 d5_wd_reg_run_ 로 시작해야 함" >&2; exit 2;; esac
[ ! -e "$DEST" ] || { echo "이미 있음(덮어쓰기 금지): $DEST" >&2; exit 3; }
echo "[1] 입력 확인"
(cd "$HERE" && sha256sum -c --quiet SHA256SUMS && sha256sum -c --quiet SHA256SUMS_v2)
(cd "$BASE" && sha256sum -c --quiet baseline/reg_inputs.sha256)
(cd "$WEB" && grep -E '  (webtests|webtools)/' baseline/i1_inputs.sha256 | sha256sum -c --quiet)
echo "[2] 사본(실행 산출물·기록 제외)"
mkdir "$DEST"
tar -C "$BASE" --exclude=__pycache__ --exclude=candidate/central/runs -cf - candidate tests security tools build_edge analysis | tar -C "$DEST" -xf -
tar -C "$WEB" --exclude=__pycache__ -cf - webtests webtools | tar -C "$DEST" -xf -
mkdir -p "$DEST/baseline" "$DEST/runs" "$DEST/logs" "$DEST/candidate/central/runs"
cp "$BASE/baseline/reg_inputs.sha256" "$DEST/baseline/base.sha256"
echo "[3] 수정 diff와 시험"
for p in agent_edge_connected_v2 reg_repeat_checks_v2; do patch -d "$DEST" -p1 --no-backup-if-mismatch -i "$HERE/patches/$p.patch"; done
cp "$HERE/tests/test_edge_connected_v2.py" "$DEST/tests/test_edge_connected.py"
cp "$HERE/tools/reg_unit_v2.sh" "$DEST/analysis/"
echo "[4] 결과 확인"
[ -z "$(find "$DEST" -name '*.rej' -o -name '*.orig')" ] || { echo "거부 조각이 남음" >&2; exit 4; }
changed=$( (cd "$DEST" && sha256sum -c --quiet baseline/base.sha256 2>/dev/null || true) | sed -E 's/: .*//' | LC_ALL=C sort | tr '\n' ' ')
want="candidate/fleet_control/agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py tests/vnet/i1r_scenario.py "
echo "달라진 파일: $changed"
[ "$changed" = "$want" ] || { echo "예상 밖의 차이: 중단(기대: $want)" >&2; exit 5; }
echo "공유 기준(보존 v2, f8과 같은 해시) 확인"
(cd "$DEST" && printf '%s  %s\n' \
  3c8184d156e7a42f tests/vnet/evidence_rules.py c42293de8b34e2c5 tests/vnet/preserve_raw.py \
  6aa1bcdac6c7e654 analysis/verify_raw.py 82d37f8122641967 tests/test_preserve_rules.py |
  while read -r want_hash f; do got=$(sha256sum "$f" | cut -c1-16); [ "$got" = "$want_hash" ] || { echo "공유 기준 불일치: $f $got" >&2; exit 6; }; done)
(cd "$DEST" && find candidate tests security tools build_edge analysis webtests webtools -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$DEST/baseline/reg_inputs.sha256"
echo "OK $DEST 입력 해시 $(sha256sum "$DEST/baseline/reg_inputs.sha256" | cut -c1-16) ($(wc -l < "$DEST/baseline/reg_inputs.sha256")개)"
