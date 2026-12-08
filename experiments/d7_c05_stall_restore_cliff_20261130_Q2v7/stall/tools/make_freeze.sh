#!/usr/bin/env bash
# 시작 전 고정값(freeze.json) 생성: 실행기가 각 실행에 남길 것과 같은 명령으로 입력·설치본 해시를 만든다. 출력이 있으면 실패.
# 사용: make_freeze.sh <출력 freeze.json>
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$HERE/../../.." && pwd)"; OUT="${1:?}"
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
T="$(mktemp -d)"
for pair in A:A_base B:B_o6; do S=${pair%:*}; P=${pair#*:}
  ( cd "$HERE/candidate" && sha256sum limo_v1_sim.launch.py explore_safety_pause.py "params/$P.yaml" assets/limo_eval_diff_contact.sdf assets/lounge_contact_world.sdf ) > "$T/$S"
  sha256sum "$HERE/tools/ab_one_run.sh" "$HERE/tools/ab_batch.sh" >> "$T/$S"
done
( cd "$REPO/capstone_ws/install" && find limo_capstone limo_depth_obstacles explore_lite -type f \( -name '*.py' -o -name 'explore' -o -name '*.yaml' -o -name '*.sdf' \) ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$T/installed"
python3 -I - "$T" "$OUT" <<'PY'
import hashlib, json, sys
from pathlib import Path
t, out = Path(sys.argv[1]), Path(sys.argv[2])
def parse(p):
    d = {}
    for line in p.read_text().splitlines():
        h, _, n = line.partition('  ')
        d[Path(n).name if n.startswith('/') else n] = h
    return d
with open(out, 'x') as f:
    json.dump({'inputs': {s: parse(t / s) for s in 'AB'},
               'installed_sha256_of_list': hashlib.sha256((t / 'installed').read_bytes()).hexdigest(),
               'installed_files': len((t / 'installed').read_text().splitlines())}, f, indent=1)
PY
echo "$OUT"
