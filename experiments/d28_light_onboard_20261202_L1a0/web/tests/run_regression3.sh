#!/usr/bin/env bash
# [Claude-04 D28] 기존 시험을 원본(base)과 후보에 같은 조건으로 실행해 비교한다. 프로젝트는 읽기 전용, 결과 폴더만 쓰기. 격리 namespace.
set -u
WEB=$(cd "$(dirname "$0")/.." && pwd); D28=$(dirname "$WEB"); ROOT=$(cd "$D28/../.." && pwd); OUT="$D28/runs/claude04_$1"
mkdir "$OUT" || exit 2
for side in base cand; do
  t="$OUT/tree_$side"; mkdir -p "$t/fleet_control"
  src="$WEB/fleet_control"; [ $side = base ] && src="$WEB/base_fleet_control"; [ $side = cand ] && src="$WEB/fleet_control_v3"
  cp -a "$src/server" "$src/agent" "$t/fleet_control/"
  cp -a "$ROOT/fleet_control/tests" "$ROOT/fleet_control/scripts" "$ROOT/fleet_control/docs" "$t/fleet_control/"
  ln -s "$ROOT/capstone_ws" "$t/capstone_ws"
done
cd "$ROOT/fleet_control/tests"
{ grep -l "mapping\|readiness\|operating_mode\|map_registry\|http_api\|agent_node\|ros_adapter" test_*.py; ls test_*.cjs test_*.mjs; } | sort -u > "$OUT/list.txt"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-900} 9 || { echo LOCK_BUSY; exit 75; }
WS=$ROOT/capstone_ws/install
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 10 timeout 560 unshare -rnmpf --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  touch $ROOT/.c04_ro_probe 2>/dev/null && { echo RO_NOT_ENFORCED; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash && source $WS/limo_msgs/share/limo_msgs/local_setup.bash
  export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 HOME=/tmp
  NODE=\$(command -v node || true)
  while read -r f; do
    for side in base cand; do
      t=$OUT/tree_\$side/fleet_control
      case \$f in *.py) c='python3 -s';; *) c='node';; esac
      (cd \$t/tests && PYTHONPATH=\$t/server:\$t/agent/limo_robot_agent:\$PYTHONPATH timeout 25 \$c \$f > $OUT/\$side.\$f.log 2>&1); echo \"\$side \$f \$?\" >> $OUT/rc.txt
    done
  done < $OUT/list.txt
"
echo rc=$?; python3 - "$OUT" <<'PY'
import sys; from pathlib import Path
o = Path(sys.argv[1]); r = {}
for line in (o/'rc.txt').read_text().split('\n'):
    if line: s, f, c = line.split(); r.setdefault(f, {})[s] = int(c)
n = len((o/'list.txt').read_text().split())
same_pass = [f for f, v in r.items() if v.get('base') == 0 and v.get('cand') == 0]
same_fail = [f for f, v in r.items() if v.get('base') != 0 and v.get('base') == v.get('cand')]
diff = {f: v for f, v in r.items() if v.get('base') != v.get('cand')}
print('listed', n, 'ran', len(r), 'both_pass', len(same_pass), 'both_fail_same_rc', len(same_fail))
print('DIFF', diff); print('BOTH_FAIL', sorted(same_fail))
PY
