#!/usr/bin/env bash
# ACL 시험 1회(변형 1개): 허가된 구독은 받고, 거부된 구독은 충돌·우회 없이 실패하는지. iso_run.sh 안에서 실행한다(전용 /dev/shm, lo만).
# 사용: iso_run.sh tools/repro_acl.sh <변형> <출력 폴더(새로 만듦)> <keystore>
# 판정(결과 줄): allowed_recv>0 그리고 denied_rc==0·denied_created==false·denied_error!=null·denied_recv==0 → OK. 거부 쪽 rc<0 또는 139 → CRASH. created==true → BYPASS.
set -u
V="$1"; OUT="$2"; KS="$3"; HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$OUT" || exit 2
sec() { env ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$KS" ROS_SECURITY_ENCLAVE_OVERRIDE="$1" \
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${D5_REPRO_DOMAIN:-197}" PYTHONUNBUFFERED=1 "$HERE/variant_env.sh" "$V" "${@:2}"; }
sec /probe/pub python3 -s -B "$HERE/acl_probe.py" pub 9 > "$OUT/pub.log" 2>&1 & P=$!
sleep 1.5
sec /probe/sub python3 -s -B "$HERE/acl_probe.py" sub 3 > "$OUT/sub_allowed.log" 2>&1; A=$?
sec /probe/noperm_sub timeout 20 python3 -s -B "$HERE/acl_probe.py" sub 3 > "$OUT/sub_denied.log" 2>&1; D=$?
wait $P; PR=$?
python3 -I - "$V" "$A" "$D" "$PR" "$OUT" <<'PY'
import json, sys
v, a, d, pr, out = sys.argv[1:]
def last(name):
    try:
        for l in reversed(open('%s/%s' % (out, name), errors='replace').read().splitlines()):
            if l.startswith('{') and '}' in l:          # 비동기 로그가 같은 줄 뒤에 붙을 수 있다
                return json.loads(l[:l.rindex('}') + 1])
    except Exception:
        pass
    return {}
al, de = last('sub_allowed.log'), last('sub_denied.log')
a, d = int(a), int(d)
if d < 0 or d >= 128:
    verdict = 'CRASH'
elif de.get('created'):
    verdict = 'BYPASS'
elif a == 0 and al.get('received', 0) > 0 and de.get('error') and de.get('received', 0) == 0:
    verdict = 'OK'
else:
    verdict = 'OTHER'
import re
lg = open('%s/sub_denied.log' % out, errors='replace').read()
m = re.search(r'^node ok (.*)$', lg, re.M)
libs = ','.join(x.split('/')[-1] + '@' + ('sys' if x.startswith('/opt/ros') else 'iso') for x in (m.group(1).split() if m else []))
print(json.dumps({'variant': v, 'verdict': verdict, 'allowed_rc': a, 'allowed_recv': al.get('received'), 'denied_rc': d,
                  'denied_created': de.get('created'), 'denied_error': de.get('error'), 'denied_recv': de.get('received'), 'pub_rc': int(pr), 'libs': libs}))
PY
