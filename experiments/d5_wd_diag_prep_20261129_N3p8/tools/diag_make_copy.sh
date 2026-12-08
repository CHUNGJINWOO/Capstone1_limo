#!/usr/bin/env bash
# 재시작 진단용 사본 만들기. I-1 통합 사본은 읽기만 하고, experiments/ 바로 아래의 **새** 폴더에 사본 + 계측 diff + 진단 시나리오를 만든다.
# 사용: diag_make_copy.sh <기준 사본 폴더 이름(d5_i1_int_...)> <새 폴더 이름 d5_wd_diag_run_...>
# 입력 해시가 하나라도 다르면 아무것도 만들지 않는다. 삭제 명령은 없다.
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd); EXPS=$(cd "$HERE/.." && pwd)
BASE="$EXPS/${1:?기준 사본 폴더}"; NAME="${2:?새 폴더 이름}"; DEST="$EXPS/$NAME"
case "$NAME" in d5_wd_diag_run_*) ;; *) echo "새 폴더 이름은 d5_wd_diag_run_ 로 시작해야 함" >&2; exit 2;; esac
[ ! -e "$DEST" ] || { echo "이미 있음(덮어쓰기 금지): $DEST" >&2; exit 3; }
echo "[1] 입력 확인"
(cd "$HERE" && sha256sum -c --quiet SHA256SUMS)
(cd "$BASE" && sha256sum -c --quiet baseline/i1_inputs.sha256)
echo "[2] 사본(실행 산출물·기록 제외): $BASE ($(sha256sum "$BASE/baseline/i1_inputs.sha256" | cut -c1-16))"
mkdir "$DEST"
tar -C "$BASE" --exclude=__pycache__ --exclude=candidate/central/runs -cf - candidate tests security tools build_edge analysis | tar -C "$DEST" -xf -
mkdir -p "$DEST/baseline" "$DEST/runs" "$DEST/logs" "$DEST/candidate/central/runs"
cp "$BASE/baseline/i1_inputs.sha256" "$DEST/baseline/base.sha256"
echo "[3] 계측 diff와 진단 시나리오"
patch -d "$DEST" -p1 --no-backup-if-mismatch -i "$HERE/patches/diag_instrument.patch"
cp "$HERE/tests/i1d_scenario.py" "$DEST/tests/vnet/"
cp "$HERE/tools/diag_vrun.sh" "$HERE/tools/diag_timeline.py" "$DEST/analysis/"
echo "[4] 결과 확인: 기준과 다른 파일은 계측 대상 3개뿐이어야 한다"
[ -z "$(find "$DEST" -name '*.rej' -o -name '*.orig')" ] || { echo "거부 조각이 남음" >&2; exit 4; }
changed=$( (cd "$DEST" && grep -E '  (candidate|tests|security|tools|build_edge|analysis)/' baseline/base.sha256 | sha256sum -c --quiet 2>/dev/null || true) | sed -E 's/: .*//' | LC_ALL=C sort | tr '\n' ' ')
echo "달라진 파일: $changed"
[ "$changed" = "tests/vnet/driver.py tests/vnet/local_side.sh tests/vnet/wd_observer.py " ] || { echo "예상 밖의 차이: 중단" >&2; exit 5; }
(cd "$DEST" && find candidate tests security tools build_edge analysis -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$DEST/baseline/diag_inputs.sha256"
echo "OK $DEST 입력 해시 $(sha256sum "$DEST/baseline/diag_inputs.sha256" | cut -c1-16) ($(wc -l < "$DEST/baseline/diag_inputs.sha256")개)"
