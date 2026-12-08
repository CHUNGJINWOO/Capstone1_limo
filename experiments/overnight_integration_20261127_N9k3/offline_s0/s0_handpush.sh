#!/usr/bin/env bash
# 경로 D 오프라인 확인(시뮬 전용): 잠금 스택 + 웹 Worker 와 같은 SLAM 명령 → /sim/push 로 이동(사람이 밀기 흉내) → CLI 저장.
# 확인: driver 입력 구동 명령 0, /map 성장, 저장 4파일. 사용: s0_handpush.sh <새 결과 이름>
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash; source ../../../capstone_ws/install/setup.bash; source ws/install/setup.bash
FP=$(cd ../../field_prep_20261127_L7q2 && pwd); N=$1; OUT=$PWD/results/$N; mkdir "$OUT" || exit 9
for r in runs/*/; do [ -f "$r/pgids" ] && [ ! -f "$r/down_leftover_after_sigint.txt" ] && python3 s0_down.py "$r" >/dev/null; done
RUN=$(./s0_fresh.sh $N --hand-push --nav2-c2 --lidar-jitter --agent-overlay $FP/sim_agent_v4s_ws/install/local_setup.bash | tail -1) || { echo STACK_START_FAILED; exit 3; }
export ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source $RUN/profile_overlay/local_setup.bash
P=$PWD/ws/install/limo_capstone/share/limo_capstone/config/integrated_slam_params.yaml
setsid ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file $P -p use_sim_time:=false -p scan_topic:=/scan_slam > "$OUT/slam.log" 2>&1 &
SL=$!; sleep 8
timeout 200 python3 - "$OUT" <<'PY' | tee "$OUT/probe.log"
import json, sys, time, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray
from rclpy.qos import QoSProfile, DurabilityPolicy
rclpy.init(); n = rclpy.create_node('s0_handpush'); S = {'cells': [], 'drv': 0, 'xy': None, 'dist': 0.0}
def mp(m): S['cells'].append(sum(1 for v in m.data if v >= 0))
def drv(m): S['drv'] += int(abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3)
def truth(m):
    x, y = m.data[:2]
    if S['xy']: S['dist'] += ((x - S['xy'][0]) ** 2 + (y - S['xy'][1]) ** 2) ** .5
    S['xy'] = (x, y)
n.create_subscription(OccupancyGrid, '/map', mp, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(Twist, '/limo_driver/cmd_vel', drv, 50); n.create_subscription(Float64MultiArray, '/sim/ground_truth', truth, 50)
p = n.create_publisher(Twist, '/sim/push', 10)
def run(v, w, t):
    end = time.time() + t; last = 0
    while time.time() < end:
        if time.time() - last > .05:
            m = Twist(); m.linear.x = float(v); m.angular.z = float(w); p.publish(m); last = time.time()
        rclpy.spin_once(n, timeout_sec=.02)
run(0, 0, 5); c0 = S['cells'][-1] if S['cells'] else 0
for v, w, t in ((0.12, 0, 8), (0, 0.4, 4), (0.12, 0, 8), (0, -0.4, 8), (0.12, 0, 8), (0, 0.4, 8), (0, 0, 6)):
    run(v, w, t)
res = {'cells_start': c0, 'cells_end': S['cells'][-1] if S['cells'] else 0, 'maps': len(S['cells']), 'dist_m': round(S['dist'], 2), 'driver_nonzero_msgs': S['drv']}
print(json.dumps(res)); json.dump(res, open(sys.argv[1] + '/summary.json', 'w'))
rclpy.shutdown()
PY
timeout 60 ros2 run nav2_map_server map_saver_cli -f "$OUT/map" --free 0.196 --ros-args -p map_subscribe_transient_local:=true > "$OUT/raster.log" 2>&1; echo "map_saver rc=$?"
timeout 60 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$OUT/graph'}" > "$OUT/serialize.log" 2>&1; echo "serialize rc=$?"
ls -l "$OUT" | awk '{print $5, $9}'
kill -INT -- -$SL 2>/dev/null; sleep 3; python3 s0_down.py $RUN > "$OUT/down.log" 2>&1
echo "beam_count_errors=$(grep -c 'LaserRangeScan contains' "$OUT/slam.log")"
echo HANDPUSH_DONE run=$RUN
