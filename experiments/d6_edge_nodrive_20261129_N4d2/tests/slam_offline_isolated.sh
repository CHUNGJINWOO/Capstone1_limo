#!/usr/bin/env bash
# [D6 2026-11-30 Claude-03] 독립 SLAM·지도 저장·복구 격리 시험(분산 시스템·주행 시스템과 독립). 실차 없음.
#   기록된 실제 LIMO bag의 /scan·/tf·/tf_static을 재생(--clock)해 slam_toolbox(통합 매개변수, scan_topic=/scan, sim time)로 지도를 만들고
#   (1) map_saver_cli로 PGM·YAML 저장 (2) serialize_map으로 pose graph 저장 (3) verify_map_bundle.py --map-server로 파일 일관성 확인
#   (4) 새 slam_toolbox에 deserialize_map → 다시 나온 /map을 저장 PGM과 대조(복구 확인).
# 판정 기준(미리 정함): 저장 파일 4종 존재, verify FAIL 0, 복구 /map 해상도·크기 일치, 점유 셀 Jaccard ≥ 0.95.
# 확인하지 못하는 것: 지도가 실제 공간과 맞는지, 현장 실시간 성능, 복구 후 이어서 맵핑.
# 사용(격리): flock ... unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && D5_ISOLATED=1 <이 스크립트> <기록 폴더> <bag> <배속>"
set -u
OUT="${1:?}"; BAG="${2:?}"; RATE="${3:-2}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$HERE/../.." && pwd)"
VERIFY="$REPO/experiments/overnight_integration_20261127_N9k3/offline_s0/verify_map_bundle.py"
[ "${D5_ISOLATED:-}" = 1 ] || { echo '격리 이름공간에서만' >&2; exit 2; }
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
mkdir -p "$OUT/bundle"; R="$OUT/result.txt"; : > "$R"
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=230 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
pass() { echo "PASS $*" | tee -a "$R"; }; fail() { echo "FAIL $*" | tee -a "$R"; F=1; }; F=0
export D6_SCAN_TOPIC="${D6_SCAN_TOPIC:-/scan_slam}"
echo "INFO scan_topic=$D6_SCAN_TOPIC" | tee -a "$R"
python3 -s - "$REPO/capstone_ws/src/limo_capstone/config/integrated_slam_params.yaml" "$OUT/slam_params.yaml" <<'EOF'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])); p = d['slam_toolbox']['ros__parameters']
import os
p['scan_topic'] = os.environ.get('D6_SCAN_TOPIC', '/scan'); p['use_sim_time'] = True   # [s2] 기본은 /scan_slam(정규화 중계), D6_SCAN_TOPIC로 바꾼다
yaml.safe_dump(d, open(sys.argv[2], 'w')); print('params', {k: p[k] for k in ('scan_topic', 'resolution', 'mode', 'base_frame', 'odom_frame')})
EOF
sha256sum "$BAG"/*.db3 "$OUT/slam_params.yaml" > "$OUT/inputs.sha256"
# ---- 1단계: 재생 + 맵핑 ----
# [s2] Central 그래프와 같은 빔 수 정규화(scan_normalizer_core)를 중계로 붙인다(D6_SCAN_TOPIC=/scan이면 생략 — s1과 같은 조건)
NORM=""; if [ "$D6_SCAN_TOPIC" = /scan_slam ]; then
  setsid python3 -s -B "$HERE/tests/scan_norm_relay.py" "$REPO/experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/scan_normalizer_core.py" \
    --ros-args -p use_sim_time:=true > "$OUT/norm_relay.log" 2>&1 & NORM=$!; fi
setsid ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file "$OUT/slam_params.yaml" > "$OUT/slam1.log" 2>&1 & S1=$!
sleep 3
ros2 bag play "$BAG" --clock --topics /scan /tf /tf_static -r "$RATE" --disable-keyboard-controls > "$OUT/play.log" 2>&1; echo "INFO play_rc=$?" | tee -a "$R"
sleep 4
# ---- 2단계: 저장(현장 명령과 같은 형태) ----
timeout 30 ros2 run nav2_map_server map_saver_cli -f "$OUT/bundle/map" --free 0.196 --ros-args -p use_sim_time:=true > "$OUT/map_saver.log" 2>&1; echo "INFO map_saver_rc=$?" | tee -a "$R"
timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$OUT/bundle/map'}" > "$OUT/serialize.log" 2>&1; echo "INFO serialize_rc=$? $(grep -o 'result=[0-9]*' "$OUT/serialize.log")" | tee -a "$R"
kill -INT -- -"$S1"; for i in $(seq 1 40); do kill -0 "$S1" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$S1" 2>/dev/null; wait "$S1"; echo "INFO slam1_rc=$?" | tee -a "$R"
[ -n "$NORM" ] && { kill -INT -- -"$NORM"; sleep 1; kill -KILL -- -"$NORM" 2>/dev/null; wait "$NORM" 2>/dev/null; echo "INFO $(grep relayed "$OUT/norm_relay.log")" | tee -a "$R"; }
# [s2 판정 추가 — 더 엄격하게] s1은 파일·복구 대조만 보고 빈 지도를 통과시켰다. 버린 스캔 0, 점유 셀 ≥ 500을 함께 본다.
rej="$(grep -c 'LaserRangeScan contains' "$OUT/slam1.log")"; [ "$rej" = 0 ] && pass "no_rejected_scans" || fail "rejected_scan_warnings=$rej"
for f in map.pgm map.yaml map.posegraph map.data; do [ -s "$OUT/bundle/$f" ] && pass "saved:$f($(stat -c %s "$OUT/bundle/$f") B)" || fail "missing:$f"; done
(cd "$OUT/bundle" && sha256sum map.* > SHA256SUMS)
# ---- 3단계: 파일 일관성(실제 nav2_map_server 로드 포함) ----
python3 -s -B "$VERIFY" "$OUT/bundle" --map-server --out "$OUT/verify.json" > "$OUT/verify.log" 2>&1; vr=$?
nf="$(python3 -c "import json;d=json.load(open('$OUT/verify.json'));print(sum(1 for c in d['checks'] if not c.get('ok')))" 2>/dev/null)"
[ "$vr" = 0 ] && [ "${nf:-1}" = 0 ] && pass "verify_map_bundle(fail=0)" || fail "verify_map_bundle(rc=$vr fail=${nf:-?})"
occ="$(python3 -c "import json;d=json.load(open('$OUT/verify.json'));import re;c=[x for x in d['checks'] if x['name'].startswith('unknown·free·occupied')][0];print(re.search(r\"'occupied': (\\d+)\",c['detail']).group(1))" 2>/dev/null)"
[ "${occ:-0}" -ge 500 ] && pass "map_occupied_cells=$occ(>=500)" || fail "map_occupied_cells=${occ:-?}(<500)"
# ---- 4단계: 복구 — 새 slam_toolbox(실시각)에 pose graph를 불러 /map을 다시 받는다 ----
python3 -I - "$OUT/slam_params.yaml" "$OUT/slam_params_restore.yaml" <<'EOF'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])); d['slam_toolbox']['ros__parameters']['use_sim_time'] = False   # 재생 /clock 없이 지도 발행 타이머가 돌게
yaml.safe_dump(d, open(sys.argv[2], 'w'))
EOF
setsid ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file "$OUT/slam_params_restore.yaml" > "$OUT/slam2.log" 2>&1 & S2=$!
sleep 3
# match_type 1 = START_AT_FIRST_NODE(저장된 첫 노드 위치에서 시작)
timeout 60 ros2 service call /slam_toolbox/deserialize_map slam_toolbox/srv/DeserializePoseGraph "{filename: '$OUT/bundle/map', match_type: 1}" > "$OUT/deserialize.log" 2>&1; echo "INFO deserialize_rc=$?" | tee -a "$R"
python3 -s -B - "$OUT/bundle/map.pgm" "$OUT/bundle/map.yaml" > "$OUT/restore_compare.txt" 2>&1 <<'EOF'
import sys, time, yaml, rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
pgm, meta = open(sys.argv[1], 'rb').read(), yaml.safe_load(open(sys.argv[2]))
tok = pgm.split(maxsplit=4); w, h = int(tok[1]), int(tok[2]); px = tok[4][:w * h]
occ_saved = {(x, h - 1 - r) for r in range(h) for x in range(w) if px[r * w + x] == 0}   # PGM 0 = 점유, 행은 위→아래(y 뒤집힘)
rclpy.init(); n = rclpy.create_node('d6_restore_check'); got = []
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda m: got.append(m), qos)
end = time.time() + 40
while time.time() < end and not got: rclpy.spin_once(n, timeout_sec=0.2)
if not got:
    print('RESTORE_MAP none'); sys.exit(1)
m = got[-1]; gw, gh, res = m.info.width, m.info.height, m.info.resolution
occ = {(i % gw, i // gw) for i, v in enumerate(m.data) if v == 100}
# 원점이 같으면 셀 좌표가 그대로 대응한다. 다르면 원점 차이를 셀 단위로 옮겨 맞춘다.
dx = (m.info.origin.position.x - meta['origin'][0]) / res; dy = (m.info.origin.position.y - meta['origin'][1]) / res
# [s3] s2는 반 셀 근처 차이를 round로 -1 셀로 옮겨 대조가 어긋난 것으로 의심된다. 원점 차이 실수값을 출력하고,
#      차이가 0.5셀 미만이면 이동 0, 그 이상이면 반올림(지도 저장기 YAML의 원점 자릿수 반올림 차이만 흡수 — 기준 0.95는 그대로).
# [s4] s3 분석: 복구 격자는 이동 0에서 저장 PGM과 셀 100% 같았다. 차이는 map_saver가 YAML 원점을 반올림해 쓴 것(-16.5 vs -16.5315)뿐이다.
#      같은 래스터라이저 출력끼리라 격자 색인을 그대로 맞대고(이동 0), YAML 원점 오차는 따로 보고한다(1셀 이상이면 실패).
ox = oy = 0
print('YAML_ORIGIN_ERROR_M %.4f %.4f' % (dx * res, dy * res))
print('ORIGIN restored %.6f,%.6f saved_yaml %.6f,%.6f diff_cells %.4f,%.4f' % (m.info.origin.position.x, m.info.origin.position.y, meta['origin'][0], meta['origin'][1], dx, dy))
import numpy as np
np.savez_compressed(sys.argv[1].replace('map.pgm', 'restored_grid.npz'), data=np.array(m.data, dtype=np.int8).reshape(gh, gw),
                    origin=np.array([m.info.origin.position.x, m.info.origin.position.y]), resolution=res)
occ = {(x + ox, y + oy) for x, y in occ}
j = len(occ & occ_saved) / max(1, len(occ | occ_saved))
print('RESTORE_MAP size %dx%d res %.3f saved %dx%d res %.3f origin_shift_cells %d,%d occ_restored %d occ_saved %d jaccard %.4f'
      % (gw, gh, res, w, h, meta['resolution'], ox, oy, len(occ), len(occ_saved), j))
n.destroy_node(); rclpy.try_shutdown()
EOF
cat "$OUT/restore_compare.txt" | tee -a "$R"
line="$(grep RESTORE_MAP "$OUT/restore_compare.txt")"
jac="$(echo "$line" | grep -oE 'jaccard [0-9.]+' | awk '{print $2}')"
echo "$line" | grep -qE 'res 0\.050 saved [0-9]+x[0-9]+ res 0\.050' && pass restore_resolution_match || fail restore_resolution
sz="$(echo "$line" | awk '{print $3}')"; sv="$(echo "$line" | awk '{print $7}')"; [ -n "$sz" ] && [ "$sz" = "$sv" ] && pass "restore_size_match($sz)" || fail "restore_size($sz vs $sv)"
awk -v j="${jac:-0}" 'BEGIN{exit !(j >= 0.95)}' && pass "restore_occupied_jaccard($jac>=0.95)" || fail "restore_occupied_jaccard(${jac:-none})"
oe="$(grep -oE 'diff_cells [-0-9.]+,[-0-9.]+' "$OUT/restore_compare.txt" | awk '{print $2}')"
awk -v d="$oe" 'BEGIN{split(d,a,","); exit !((a[1]<1 && a[1]>-1) && (a[2]<1 && a[2]>-1))}' && echo "WARN yaml_origin_rounding_cells=$oe(map_saver YAML 원점 반올림, 1셀 미만)" | tee -a "$R" || fail "yaml_origin_error_cells=$oe(>=1)"
kill -INT -- -"$S2"; for i in $(seq 1 40); do kill -0 "$S2" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$S2" 2>/dev/null; wait "$S2"; echo "INFO slam2_rc=$?" | tee -a "$R"
grep -ciE "segfault|terminate called|Aborted" "$OUT"/slam*.log | sed 's/^/INFO crash_lines /' | tee -a "$R"
echo "RESULT $([ $F = 0 ] && echo SLAM_OFFLINE_PASS || echo SLAM_OFFLINE_FAIL) rate=$RATE" | tee -a "$R"
exit $F
