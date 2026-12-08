#!/usr/bin/env bash
# 동결 기준선에서 **실행 사본**을 만든다. 시험 기록(logs/, runs/, candidate/central/runs)은 실행 사본에만 쌓이고 기준선은 읽기 전용으로 남는다.
# 실행기(run_vnet.sh 등)는 자기 경로를 실험 폴더로 삼으므로 코드 수정 없이 기록 위치를 분리하려면 전체를 복사해야 한다.
# 사용: <기준선>/tools/make_run_copy.sh <새 실행 사본 폴더(experiments/ 바로 아래)>
set -euo pipefail
BASE="$(cd "$(dirname "$0")/.." && pwd)"
DEST="${1:?새 실행 사본 폴더}"
[ ! -e "$DEST" ] || { echo "이미 있음(덮어쓰기 금지): $DEST" >&2; exit 3; }
[ "$(cd "$(dirname "$DEST")" && pwd)" = "$(dirname "$BASE")" ] || { echo "실행 사본은 기준선과 같은 폴더(experiments/) 바로 아래여야 한다" >&2; exit 4; }
check() {   # check <루트>: 제품·분석·산출물 해시 전부
  (cd "$1" && sha256sum -c --quiet baseline/candidate.sha256 && sha256sum -c --quiet baseline/analysis.sha256 \
    && sha256sum -c --quiet baseline/ingest_binary.sha256) \
  && (cd "$1/build_ingest" && sha256sum -c --quiet ../baseline/ingest_outputs.sha256) \
  && (cd "$1/build_edge/install" && sha256sum -c --quiet ../../baseline/edge_install_f8_after.sha256)
}
check "$BASE" || { echo "기준선 해시 불일치: 만들지 않음" >&2; exit 5; }
cp -a "$BASE" "$DEST"
chmod -R u+w "$DEST"                      # 실행 사본만 쓰기 가능. 기준선 권한은 바꾸지 않는다.
mkdir -p "$DEST/logs" "$DEST/runs"
cp -a "$DEST/fixtures/arm_prefix_tree" "$DEST/logs/arm_prefix_tree"
check "$DEST" || { echo "실행 사본 해시 불일치" >&2; exit 6; }
printf 'baseline=%s\ncreated=%s\ncandidate=%s\nanalysis=%s\n' "$(basename "$BASE")" "$(date -Is)" \
  "$(sha256sum "$BASE/baseline/candidate.sha256" | cut -c1-16)" "$(sha256sum "$BASE/baseline/analysis.sha256" | cut -c1-16)" > "$DEST/RUN_COPY_OF.txt"
echo "RUN_COPY_READY $DEST"
