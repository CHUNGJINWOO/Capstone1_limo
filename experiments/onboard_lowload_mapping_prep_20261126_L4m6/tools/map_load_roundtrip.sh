#!/usr/bin/env bash
# 지도 로딩·저장 왕복 검사 (오프라인, netns lo 전용, ROS_DOMAIN_ID 193 — 승인 대역). 원본 지도는 읽기만 한다.
#   OUT=<새 폴더> map_load_roundtrip.sh <map.yaml>
# 단계: ① 원본 YAML 그대로 Nav2 map_server 로드 → /map 셀 수(free 0 / occ 100 / unknown -1)
#       ② 같은 PGM을 가리키는 사본 YAML(free_thresh만 0.196) 로드 → 셀 수
#       ③ ②를 map_saver_cli 기본값으로 저장 → 그 YAML(free_thresh) 확인 → 재로드 셀 수
#       ④ ②를 map_saver_cli --free 0.196 으로 저장 → 재로드 셀 수
# 왜: PNG 표시(사람이 보는 그림)와 실제 ROS 로딩 결과(로봇이 쓰는 격자)를 구분해 증명한다.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then : "${OUT:?}"; [ ! -e "$OUT" ] || exit 3; mkdir -p "$OUT"; export OUT; exec unshare -rn "$0" --inner "$1"; fi
Y=$(readlink -f "$2"); set +u; source /opt/ros/humble/setup.bash; ip link set lo up
export ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS2CLI_NO_DAEMON=1 ROS_LOG_DIR="$OUT/roslog" PYTHONDONTWRITEBYTECODE=1
cp "$Y" "$OUT/original.yaml"; sha256sum "$Y" "$(dirname "$Y")/$(python3 -c "import yaml;print(yaml.safe_load(open('$Y'))['image'])")" > "$OUT/source.sha256"
PGM="$(dirname "$Y")/$(python3 -c "import yaml;print(yaml.safe_load(open('$Y'))['image'])")"
python3 - "$Y" "$PGM" "$OUT/derived_0196.yaml" <<'PY'
import sys, yaml
y = yaml.safe_load(open(sys.argv[1])); y['image'] = sys.argv[2]; y['free_thresh'] = 0.196
open(sys.argv[3], 'w').write(yaml.safe_dump(y))
PY
sed -i "s|^image: .*|image: $PGM|" "$OUT/original.yaml"   # 사본만 이미지 경로를 절대경로로(원본 파일 무변경)
count() {   # $1=label $2=yaml : map_server 로드 후 /map 셀 분포 기록
  setsid ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$2" > "$OUT/ms_$1.log" 2>&1 & local P=$!
  sleep 1.5; ros2 lifecycle set /map_server configure >/dev/null; ros2 lifecycle set /map_server activate >/dev/null
  python3 - "$1" >> "$OUT/counts.jsonl" <<'PY'
import sys, json, rclpy, time
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
rclpy.init(); n = rclpy.create_node('roundtrip_probe'); box = []
n.create_subscription(OccupancyGrid, '/map', box.append, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
t = time.time()
while not box and time.time() - t < 8: rclpy.spin_once(n, timeout_sec=0.2)
m = box[0] if box else None
d = {'label': sys.argv[1], 'received': bool(m)}
if m: d.update(free=sum(1 for v in m.data if v == 0), occupied=sum(1 for v in m.data if v == 100), unknown=sum(1 for v in m.data if v == -1),
               other=sum(1 for v in m.data if v not in (0, 100, -1)), size=[m.info.width, m.info.height])
print(json.dumps(d)); n.destroy_node(); rclpy.shutdown()
PY
  if [ -n "${3:-}" ]; then ros2 run nav2_map_server map_saver_cli -f "$OUT/$3" $4 --ros-args -p map_subscribe_transient_local:=true > "$OUT/saver_$3.log" 2>&1 || echo "saver $3 failed" >> "$OUT/counts.jsonl"; fi
  kill -INT -- -$P 2>/dev/null; sleep 0.8; kill -KILL -- -$P 2>/dev/null || true
}
count original "$OUT/original.yaml"
count derived_0196 "$OUT/derived_0196.yaml" saved_default ""
count derived_0196_again "$OUT/derived_0196.yaml" saved_free0196 "--free 0.196"
grep -H "free_thresh" "$OUT"/saved_*.yaml >> "$OUT/counts.jsonl" || true
count reload_saved_default "$OUT/saved_default.yaml"
count reload_saved_free0196 "$OUT/saved_free0196.yaml"
