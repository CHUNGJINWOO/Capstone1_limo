#!/usr/bin/env bash
# 기존 Fleet 시험(webtests/regress.py)을 기준(V3e)과 후보에 같은 조건으로 돌린다. ROS 환경 없음(필요한 시험은 SKIP_NO_ROS).
# 사용: tools/run_regress.sh <새 실행 이름> <기준 candidate 폴더>
# 보호: 공용 flock(비어 있지 않으면 시작하지 않음), nice 19·2코어, 새 user/net/mount/PID namespace, tmpfs /tmp, 사본에서 실행.
set -u
NAME=${1:?}; BASE=$(cd "${2:?}" && pwd)
HERE=$(cd "$(dirname "$0")/.." && pwd); RUN="$HERE/logs/$NAME"
mkdir "$RUN" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중" | tee "$RUN/summary.txt" >&2; exit 3; }
{ date; uptime; } > "$RUN/load_start.txt"
for side in base cand; do
  src=$BASE; [ $side = cand ] && src="$HERE/candidate"
  env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 19 ionice -c3 taskset -c 0-1 timeout --kill-after=10 900 \
    unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && cp -a '$src/fleet_control' /tmp/fc && mkdir /tmp/work && python3 -s -B '$HERE/webtests/regress.py' /tmp/fc '$RUN/$side.json' /tmp/work" > "$RUN/$side.log" 2>&1 9>&-
  echo "$side rc=$? $(date +%H:%M:%S) $(tail -1 "$RUN/$side.log")" | tee -a "$RUN/summary.txt"
done
{ date; uptime; } > "$RUN/load_end.txt"
python3 -I -B - "$RUN" <<'PY' | tee -a "$RUN/summary.txt"
import json, sys
run = sys.argv[1]
a, b = (json.load(open('%s/%s.json' % (run, s)))['tests'] for s in ('base', 'cand'))
diff = [(k, a.get(k, {}).get('status'), b.get(k, {}).get('status')) for k in sorted(set(a) | set(b))
        if (a.get(k, {}).get('status'), a.get(k, {}).get('failed')) != (b.get(k, {}).get('status'), b.get(k, {}).get('failed'))]
print('items base=%d cand=%d differing=%d' % (len(a), len(b), len(diff)))
for k, x, y in diff:
    print(k, x, '->', y, sorted(set(b.get(k, {}).get('failed', [])) ^ set(a.get(k, {}).get('failed', [])))[:12])
PY
