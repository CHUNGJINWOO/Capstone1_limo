#!/usr/bin/env bash
# [reg03 원인 진단] 새로 나빠진 파일과 T1 대상 파일을 두 조건으로 다시 돌린다. D1: reg03의 V4 복사본에 D8 지도 승인·복구 검사만 끈
# **진단 사본**(제품 아님) + T1. D2: V3e 복사본 + T1(같은 시험의 원래 결과). 공용 잠금, 격리, 상한 4분, 파일을 지우지 않는다.
# 사용: tools/run_reg03_diag.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); OUT="$HERE/logs/$NAME"; R3="$HERE/logs/reg03"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS; say() { echo "$*" | tee -a "$OUT/summary.txt"; }
T1="$HERE/submit/r2/T1_regression_test_accounts/T1.patch"
mkdir "$OUT/d1" "$OUT/d2"
cp -r "$R3/snap/candidate" "$OUT/d1/candidate"; cp -r --no-preserve=mode "$EXP/d5_integ_v3e_20261130_S7c5/candidate" "$OUT/d2/candidate"   # 동결본은 읽기 전용
(cd "$OUT/d1" && find candidate -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/v4_copy_before_edit.sha256"
grep '  ./candidate/' "$R3/snap_start.sha256" | sed 's#  ./#  #' | cmp -s - "$OUT/v4_copy_before_edit.sha256" && say "V4 copy = reg03 snapshot ($(sha256sum "$OUT/v4_copy_before_edit.sha256" | cut -c1-12))" || say "V4 copy differs from reg03 snapshot"
for d in d1 d2; do (cd "$OUT/$d" && patch -p1 --fuzz=0 --no-backup-if-mismatch -i "$T1") > "$OUT/$d.t1.log" 2>&1 || { say "T1 apply FAILED $d"; exit 1; }; done
S="$OUT/d1/candidate/fleet_control/server/fleet_server"
printf '\n# [reg03 진단 사본 전용] D8 지도 승인 검사를 끈다. 제품 코드가 아니다.\nSafetyMixin.saved_map_driving_problem = lambda self, mvid, real: None\nSafetyMixin.loaded_map_problem = lambda self, robot_id, mvid: None\n' >> "$S/safety.py"
printf '\n# [reg03 진단 사본 전용]\nMappingMixin.recovery_admission_problem = lambda self, parent_map_version_id: None\n' >> "$S/mapping.py"
NEW=$(python3 -I -B - "$HERE/logs/reg01/base.json" "$R3/A.json" <<'PY'
import json, sys
base, a = (json.load(open(p))['tests'] for p in sys.argv[1:3])
print(' '.join(n for n in sorted(a) if a[n]['status'] == 'FAIL' and (base[n]['status'] != 'FAIL' or set(a[n]['failed']) - set(base[n]['failed']))))
PY
)
T1M="test_map_registry_http_upload test_map_upload_resources test_r3_r4_http test_safety_context_v1_http test_server_agent_safety_e2e test_static_dashboard"
say "new-fail files: $(echo $NEW | wc -w)"
box() { env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin:/usr/local/bin LANG=C.UTF-8 \
  nice -n 19 taskset -c 0-1 timeout --kill-after=5 "$1" unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $2" 9>&-; }
box 180 "python3 -s -B '$HERE/tools/reg03_regress.py' '$OUT/d1/candidate/fleet_control' '$OUT/D1_diag_mapcheck_off.json' /tmp/work $NEW $T1M" > "$OUT/D1_diag_mapcheck_off.log" 2>&1; say "D1 진단용(지도 검사 꺼짐) rc=$? $(tail -n1 "$OUT/D1_diag_mapcheck_off.log")"
left=$((235-(SECONDS-START)))
if [ $left -gt 10 ]; then box $left "python3 -s -B '$HERE/tools/reg03_regress.py' '$OUT/d2/candidate/fleet_control' '$OUT/D2.json' /tmp/work $T1M" > "$OUT/D2.log" 2>&1; say "D2 rc=$? $(tail -n1 "$OUT/D2.log")"; else say "D2 NOT_RUN"; fi
python3 -I -B - "$HERE/logs/reg01/base.json" "$R3/A.json" "$R3/B_T1.json" "$OUT/D1_diag_mapcheck_off.json" "$OUT/D2.json" > "$OUT/classify_diag_mapcheck_off.md" <<'PY'
import json, sys
from pathlib import Path
load = lambda p: json.load(open(p))['tests'] if Path(p).is_file() else {}
base, a, b, d1, d2 = map(load, sys.argv[1:6])
print('# 진단용(지도 검사 꺼짐) — 제품·통합 통과 근거 아님\n')
print('| 파일 | V3e(reg01) | V4(reg03) | 진단용(지도 검사 꺼짐) V4+T1 | 남는 새 실패 |\n|---|---|---|---|---|')
for n in sorted(d1):
    ref = d2.get(n) or base.get(n, {})
    left = sorted(set(d1[n].get('failed', [])) - set(ref.get('failed', [])))
    print('| `%s` | %s(%d) | %s(%d) | %s(%d) | %s |' % (n, base[n]['status'], len(base[n]['failed']), a[n]['status'], len(a[n]['failed']),
                                                 d1[n]['status'], len(d1[n]['failed']), ', '.join(x.split()[0] for x in left) or '없음'))
print('\nT1 대상 비교 (V3e+T1 → V4+T1 → 검사만 끈 V4+T1)')
for n in sorted(d2):
    print('-', n, d2[n]['status'], len(d2[n]['failed']), '→', b.get(n, {}).get('status'), len(b.get(n, {}).get('failed', [])), '→', d1.get(n, {}).get('status'), len(d1.get(n, {}).get('failed', [])))
PY
say "classify rc=$?"; say "end elapsed=$((SECONDS-START))s (진단용(지도 검사 꺼짐): 원인 근거일 뿐 안전 회귀 통과 아님)"
