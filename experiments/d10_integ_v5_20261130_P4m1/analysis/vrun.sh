#!/usr/bin/env bash
# 보안 정적 피어 + 시계 감시 구성의 vnet 시험 1회와 판정 요약. 사용: vrun.sh <run_id> <시나리오> <netem|none> [VAR=값...]
cd "$(dirname "$0")/.." || exit 2
id="$1"; sc="$2"; ne="$3"; shift 3
env D5_SEC=1 D5_LINK=static "$@" timeout 460 tests/vnet/run_vnet.sh "$id" "$sc" "$ne" d5 > "runs/$id.console.log" 2>&1; rc=$?
python3 -I - "$id" "$rc" <<'PY'
import json, sys
i, rc = sys.argv[1:]
try:
    r = json.load(open('runs/%s/result.json' % i))
    print(i, 'rc', rc, r['summary'])
    for c in r['checks']:
        if c['status'] != 'PASS' or any(k in c['name'] for k in ('detect', 'wheel', 'timeline', 'nonzero_output', 'latch', 'forged', 'speed', 'mode', 'reconc', 'within_limit')):
            print('  ', c['status'], c['name'], str(c['detail'])[:330])
except Exception as e:
    print(i, 'rc', rc, 'NO RESULT', e)
PY
tail -1 "runs/$id.console.log"
