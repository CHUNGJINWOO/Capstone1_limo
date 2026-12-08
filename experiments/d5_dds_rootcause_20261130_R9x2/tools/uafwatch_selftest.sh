#!/usr/bin/env bash
# uafwatch 자체 시험(ROS·DDS·망 없음). 사용: tools/uafwatch_selftest.sh  → runs/selftest_<시각>/ 에 결과
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(dirname "$HERE")"
OUT="$ROOT/runs/selftest_$(date +%Y%m%dT%H%M%S)"; mkdir -p "$OUT/build" || exit 2
gcc -O1 -g -fPIC -shared -o "$OUT/build/libuafwatch.so" "$HERE/uafwatch.c" -ldl -lpthread 2> "$OUT/build_shim.log" || { echo "BUILD_FAIL shim"; cat "$OUT/build_shim.log"; exit 2; }
gcc -O0 -g -o "$OUT/build/uaf_toy" "$HERE/uaf_toy.c" -lpthread 2> "$OUT/build_toy.log" || { echo "BUILD_FAIL toy"; exit 2; }
fail=0
run() {  # 이름, 기대 write_after_free, 기대 double, 명령...
  local name="$1" want_w="$2" want_d="$3"; shift 3
  UAFWATCH_LOG="$OUT/$name.uaf" LD_PRELOAD="$OUT/build/libuafwatch.so" "$@" > "$OUT/$name.out" 2>&1; local rc=$?
  local w d; w=$(cat "$OUT/$name".uaf.* 2>/dev/null | grep -c "WRITE_AFTER_FREE"); d=$(cat "$OUT/$name".uaf.* 2>/dev/null | grep -c "DOUBLE_FREE_SUSPECT")
  local ok=PASS; { [ "$w" = "$want_w" ] && [ "$d" = "$want_d" ] && [ "$rc" = 0 ]; } || { ok=FAIL; fail=1; }
  echo "$ok $name rc=$rc write_after_free=$w(want $want_w) double=$d(want $want_d)" | tee -a "$OUT/summary.txt"
}
run clean 0 0 "$OUT/build/uaf_toy" clean
run uaf 1 0 "$OUT/build/uaf_toy" uaf
run double 0 1 "$OUT/build/uaf_toy" double
run python_clean 0 0 python3 -I -c "import json,hashlib; print(len(json.dumps(list(range(20000)))))"
grep -h "first_off\|bytes@\|free_bt\[[0-4]\]" "$OUT"/uaf.uaf.* 2>/dev/null | head -8 | tee -a "$OUT/summary.txt"
echo "result dir: $OUT"; exit $fail
