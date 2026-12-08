#!/usr/bin/env bash
# 권한 거부 core dump 재현(격리 netns, loopback). 사용: run_denied_crash.sh <새 run_id>. 키는 /tmp 0700, 종료 시 삭제.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; EXP="$(cd "$HERE/.." && pwd)"
if [ "${D5_CLEAN_ENV:-0}" != 1 ]; then exec "$EXP/tools/clean_env.sh" bash "$HERE/$(basename "$0")" "$@"; fi
if [ "${1:-}" != "--inner" ]; then
  OUT="$EXP/runs/${1:?run_id}"; [ ! -e "$OUT" ] || { echo "run 폴더 존재" >&2; exit 3; }; mkdir -p "$OUT"; exec unshare -rn "$0" --inner "$OUT"
fi
OUT="$2"; export D5_RUN="$(basename "$OUT")" PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
SEC="$(mktemp -d /tmp/d5sec-XXXXXX)"; chmod 700 "$SEC"; trap 'rm -rf "$SEC"' EXIT
set +u; source /opt/ros/humble/setup.bash; set -u
ip link set lo up
export ROS_DOMAIN_ID=220 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR="$OUT/ros"
python3 -I "$EXP/security/make_policy.py" probe "$OUT/policy.xml" > /dev/null
ros2 security create_keystore "$SEC/ks" > /dev/null; ros2 security generate_artifacts -k "$SEC/ks" -p "$OUT/policy.xml" > /dev/null
E=(ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$SEC/ks" ROS_SECURITY_ENCLAVE_OVERRIDE=/probe/noperm_sub)
i=0
for seq in sub,spin,destroy,shutdown sub,okpub,spin,destroy,shutdown sub,sub,spin pub,spin,destroy,shutdown cli,spin,destroy,shutdown sub,pub,cli,spin,destroy,shutdown; do
  for rep in 1 2 3; do
    i=$((i+1)); set +e; env "${E[@]}" timeout 30 python3 -s "$HERE/denied_crash.py" $seq > "$OUT/c$i.log" 2>&1; rc=$?; set -e
    echo "seq=$seq rep=$rep rc=$rc last=$(grep '^step\|^end' "$OUT/c$i.log" | tail -1)" | tee -a "$OUT/summary.txt"
  done
done
# 첫 번째로 죽은 순서를 gdb에서 다시 실행해 네이티브 스택을 남긴다.
first=$(grep -m1 -v 'rc=0 ' "$OUT/summary.txt" | sed 's/seq=\([^ ]*\) .*/\1/' || true)
if [ -n "$first" ]; then
  env "${E[@]}" timeout 90 gdb -batch -ex "set pagination off" -ex run -ex bt -ex "info signals SIGSEGV" --args /usr/bin/python3 -s "$HERE/denied_crash.py" "$first" > "$OUT/gdb.txt" 2>&1 || true
fi
sed -i "s#$SEC#<KS>#g" "$OUT"/*.log "$OUT/gdb.txt" 2>/dev/null || true
