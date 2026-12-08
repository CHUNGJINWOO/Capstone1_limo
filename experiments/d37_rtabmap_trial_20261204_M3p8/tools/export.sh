#!/usr/bin/env bash
# DB 사본에서 색상 3D 점군을 뽑는다(원본 DB 는 읽기만). 사용: export.sh <rtabmap.db> <새 폴더>
set -eo pipefail
DB="$(realpath "$1")"; OUT="$2"
[ -s "$DB" ] || { echo "DB 가 비었거나 없음" >&2; exit 2; }; [ ! -e "$OUT" ] || { echo "이미 있음" >&2; exit 2; }; mkdir -p "$OUT"
source "$(cd "$(dirname "$0")" && pwd)/rtab_env.sh"
command -v rtabmap-export >/dev/null || { echo "rtabmap-export 가 없음(RTAB-Map 설치 필요)" >&2; exit 3; }
sha256sum "$DB" > "$OUT/source.sha256"; cp --reflink=auto "$DB" "$OUT/work.db"
rtabmap-export --cloud --output cloud --output_dir "$OUT" "$OUT/work.db" > "$OUT/export.log" 2>&1
ls "$OUT"/*.ply >/dev/null 2>&1 || { echo "FAIL 점군 파일이 없음 → export.log" >&2; exit 4; }
sha256sum -c --quiet "$OUT/source.sha256"; echo "EXPORT_OK $(ls "$OUT"/*.ply)"
