#!/usr/bin/env bash
# [격리] 비특권 net·mount·pid·ipc namespace, loopback만, 프로젝트 읽기 전용. 키 저장소는 namespace의 tmpfs /tmp에만 만들고 사라진다. 사용: run_poc.sh <새 실행 이름>
set -u
H="$(cd "$(dirname "$0")" && pwd)"; N="$(cd "$H/../.." && pwd)"; ROOT="$(cd "$N/../../.." && pwd)"; OUT="$N/runs/sros_$1"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-3600} 9 || { echo LOCK_BUSY; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-3600} 8 || { echo VNET_LOCK_BUSY; exit 75; }
(cd "$N" && find bundle/localization bundle/safety tools/sros2_poc -type f ! -path '*__pycache__*' | sort | xargs sha256sum) > "$OUT/code.sha256"
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 15 timeout 600 unshare -rnmpfi --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash
  export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 HOME=/tmp ROS_LOG_DIR=/tmp/roslog
  mkdir -m 700 /tmp/sec && cd /tmp
  python3 -I $H/make_policy.py $OUT/policy.xml || exit 4
  for k in ks other_ca; do ros2 security create_keystore /tmp/sec/\$k > /dev/null && ros2 security generate_artifacts -k /tmp/sec/\$k -p $OUT/policy.xml > $OUT/keygen_\$k.log 2>&1 || { echo KEYGEN_FAIL; exit 4; }; done
  python3 -s -B $H/poc.py $OUT /tmp/sec $N/bundle plain 2>&1 | tee $OUT/plain.console
  rm -rf /dev/shm/* ; sleep 1
  python3 -s -B $H/poc.py $OUT /tmp/sec $N/bundle secure 2>&1 | tee $OUT/secure.console
"
echo rc=$? | tee "$OUT/rc.txt"
