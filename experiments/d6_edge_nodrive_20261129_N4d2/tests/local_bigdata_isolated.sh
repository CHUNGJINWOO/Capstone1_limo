#!/usr/bin/env bash
# [D6 2026-11-30 Claude-03] 같은 장치 안 대용량 영상(Depth 512 KB·RGB 922 KB, 각 30 Hz) 기록 시험: DDS 설정별 수신율과 CPU.
# 조건: default(XML 없음, SHM 허용) / link(현재 수집 XML: UDP만, writer 1200 B, 예외 depth·points) / linkall(예외에 color·ir 추가)
# 측정: 발행 수 대비 rosbag 기록 수, 기록기·발행기 CPU(초), 실제 하드디스크에 기록. 판정하지 않고 기록한다(LIMO CPU는 노트북과 다르다).
# 사용(격리): flock ... unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link add tailscale0 type dummy && ip addr add 10.88.0.1/24 dev tailscale0 && ip link set tailscale0 up && D5_ISOLATED=1 <이 스크립트> <기록 폴더> <C5r2>"
set -u
OUT="${1:?}"; C="${2:?}"; HERE="$(cd "$(dirname "$0")/.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || exit 2; [ ! -e "$OUT" ] || exit 3; mkdir -p "$OUT"; R="$OUT/result.txt"; : > "$R"
set +u; source /opt/ros/humble/setup.bash; set -u
mk() { env LINK_UNLIMITED="$2" python3 -I "$C/security/static_peer_xml.py" "$OUT/$1.base.xml" 1200 0 10.88.0.1 10.88.0.2 > /dev/null && python3 -I "$HERE/tools/peer_xml_restrict.py" "$OUT/$1.base.xml" "$OUT/$1.xml" 10.88.0.1,127.0.0.1 > /dev/null || exit 6; }
mk link "/camera/depth/image_raw,/camera/depth/points"
mk linkall "/camera/depth/image_raw,/camera/depth/points,/camera/color/image_raw,/camera/ir/image_raw"
i=0
for cond in default link linkall; do
  i=$((i + 1)); E=(env ROS_DOMAIN_ID=$((226 + i)) ROS_LOCALHOST_ONLY=0)
  [ "$cond" = default ] && E=(env ROS_DOMAIN_ID=$((226 + i)) ROS_LOCALHOST_ONLY=1) || E+=(FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/$cond.xml")
  setsid "${E[@]}" ros2 bag record -o "$OUT/bag_$cond" /camera/depth/image_raw /camera/color/image_raw > "$OUT/$cond.rec.log" 2>&1 & B=$!
  sleep 3
  t0=$(date +%s.%N); "${E[@]}" python3 -s -B "$HERE/tests/big_image_pub.py" 15 > "$OUT/$cond.pub.log" 2>&1 & P=$!
  sleep 14
  rec="$(pgrep -f "bag record -o $OUT/bag_$cond" | while read -r p; do awk '{print $14+$15}' /proc/$p/stat 2>/dev/null; done | sort -n | tail -1)"
  pub="$(awk '{print $14+$15}' /proc/$P/stat 2>/dev/null)"
  wait "$P" 2>/dev/null; sleep 2; kill -INT -- -"$B"; for k in $(seq 1 60); do kill -0 "$B" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$B" 2>/dev/null; wait "$B" 2>/dev/null
  ros2 bag info "$OUT/bag_$cond" > "$OUT/$cond.info.txt" 2>&1
  n="$(grep -o 'published [0-9]*' "$OUT/$cond.pub.log" | awk '{print $2}')"
  cnt() { awk -v t="$1" '$0 ~ "Topic: "t" " {for(i=1;i<=NF;i++) if($i=="Count:") print $(i+1)}' "$OUT/$cond.info.txt" | head -1; }
  echo "INFO $cond published=${n:-?} depth_recorded=$(cnt /camera/depth/image_raw) color_recorded=$(cnt /camera/color/image_raw) recorder_cpu_s=$(awk -v t="${rec:-0}" -v hz="$(getconf CLK_TCK)" 'BEGIN{printf "%.1f", t/hz}') publisher_cpu_s=$(awk -v t="${pub:-0}" -v hz="$(getconf CLK_TCK)" 'BEGIN{printf "%.1f", t/hz}') (발행 시작 뒤 약 14 s 시점, 구동 포함 누적)" | tee -a "$R"
done
echo "RESULT RECORDED" | tee -a "$R"
