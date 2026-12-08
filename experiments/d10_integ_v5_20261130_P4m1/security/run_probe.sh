#!/usr/bin/env bash
# Fast DDS 2.6.12 + SROS2 + Discovery Server + UDP 1200 B 호환·거부 탐침(격리 netns, loopback만).
# 사용: run_probe.sh <새 run_id>. 키 저장소는 실행마다 /tmp의 0700 임시 폴더에 만들고 끝나면 지운다(증거 폴더에는 정책·로그·결과만 남는다).
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; EXP="$(cd "$HERE/.." && pwd)"
if [ "${D5_CLEAN_ENV:-0}" != 1 ]; then exec "$EXP/tools/clean_env.sh" bash "$HERE/$(basename "$0")" "$@"; fi
if [ "${1:-}" != "--inner" ]; then
  OUT="$EXP/runs/${1:?run_id}"; [ ! -e "$OUT" ] || { echo "run 폴더 존재" >&2; exit 3; }; mkdir -p "$OUT"
  set +e; unshare -rn "$0" --inner "$OUT"; exit $?
fi
OUT="$2"; export D5_RUN="$(basename "$OUT")"
SEC="$(mktemp -d /tmp/d5sec-XXXXXX)"; chmod 700 "$SEC"; PIDS=()
cleanup() { set +e; for p in "${PIDS[@]}"; do kill -KILL $p 2>/dev/null; done; rm -rf "$SEC"; }
trap cleanup EXIT
set +u; source /opt/ros/humble/setup.bash; set -u
ip link set lo up; ip link set lo mtu 1280
export ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$EXP/candidate/config/fastdds_d2_combined_mtu1200.xml" ROS_LOG_DIR="$OUT/ros"
python3 -I "$HERE/make_policy.py" probe "$OUT/policy_probe.xml"
for ks in ks other_ca; do
  ros2 security create_keystore "$SEC/$ks" > /dev/null
  ros2 security generate_artifacts -k "$SEC/$ks" -p "$OUT/policy_probe.xml" > /dev/null
done
cp "$SEC/ks/enclaves/governance.xml" "$OUT/governance_default.xml"      # 서명 전 거버넌스(비밀 아님)
python3 -I "$HERE/ds_secure_xml.py" "$SEC/ds_sec.xml" 127.0.0.1 11811 "$SEC/ks/enclaves/probe/server" > "$OUT/ds_xml.log"
python3 -I "$HERE/ds_secure_xml.py" "$SEC/ds_plain.xml" 127.0.0.1 11812 >> "$OUT/ds_xml.log"
env -u FASTRTPS_DEFAULT_PROFILES_FILE fast-discovery-server -i 0 -x "$SEC/ds_sec.xml" > "$OUT/ds_secure.log" 2>&1 & PIDS+=($!)
env -u FASTRTPS_DEFAULT_PROFILES_FILE fast-discovery-server -i 0 -x "$SEC/ds_plain.xml" > "$OUT/ds_plain.log" 2>&1 & PIDS+=($!)
sleep 1.5
kill -0 ${PIDS[0]} && echo "secure discovery server running" || echo "SECURE_SERVER_FAILED"
# sec <enclave|none> <keystore> <port> <명령...>: 참가자 하나의 보안 환경을 만든다
sec() { local e="$1" ks="$2" port="$3"; shift 3
  if [ "$e" = none ]; then env ROS_DISCOVERY_SERVER=127.0.0.1:$port "$@"
  else env ROS_DISCOVERY_SERVER=127.0.0.1:$port ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$SEC/$ks" ROS_SECURITY_ENCLAVE_OVERRIDE="$e" "$@"; fi; }
case_run() { local name="$1" pe="$2" pk="$3" pp="$4" se="$5" sk="$6" sp="$7"
  sec "$se" "$sk" "$sp" timeout 25 python3 -s "$HERE/probe.py" sub 9 "$OUT/$name.sub.json" > "$OUT/$name.sub.log" 2>&1 & local s=$!
  sec "$pe" "$pk" "$pp" timeout 25 python3 -s "$HERE/probe.py" pub 8 "$OUT/$name.pub.json" > "$OUT/$name.pub.log" 2>&1 & local p=$!
  wait $s || true; wait $p || true
  python3 -I -c 'import json,sys
def r(p):
    try: return json.load(open(p))
    except Exception: return {"created":False,"error":"no result file"}
a,b=r(sys.argv[2]),r(sys.argv[3]); print(sys.argv[1], "pub_created=%s sent=%s | sub_created=%s received=%s intact=%s | %s %s"%(a.get("created"),a.get("sent"),b.get("created"),b.get("received"),b.get("intact"),(a.get("error") or "")[:90],(b.get("error") or "")[:90]))' "$name" "$OUT/$name.pub.json" "$OUT/$name.sub.json" | tee -a "$OUT/summary.txt"; }
# 변수 분리 시험: PROBE_VARIANT=isolate면 (보안) × (Discovery Server 사용 여부) × (전송 프로파일) × (표본 크기)를 나눈다.
ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo 2>/dev/null || true
if [ "${D5_PROBE_VARIANT:-base}" = isolate ]; then
  P1200="$EXP/candidate/config/fastdds_d2_combined_mtu1200.xml"
  iso() { local name="$1" mode="$2" disc="$3" prof="$4" size="$5"
    local pe=/probe/pub se=/probe/sub
    [ "$mode" = plain ] && { pe=none; se=none; }
    ( if [ "$prof" = default ]; then unset FASTRTPS_DEFAULT_PROFILES_FILE; else export FASTRTPS_DEFAULT_PROFILES_FILE="$prof"; fi
      export PROBE_BYTES=$size
      if [ "$disc" = nods ]; then
        run1() { local e="$1"; shift; if [ "$e" = none ]; then "$@"; else env ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$SEC/ks" ROS_SECURITY_ENCLAVE_OVERRIDE="$e" "$@"; fi; }
        run1 $se timeout 25 python3 -s "$HERE/probe.py" sub 9 "$OUT/$name.sub.json" > "$OUT/$name.sub.log" 2>&1 & s=$!
        run1 $pe timeout 25 python3 -s "$HERE/probe.py" pub 8 "$OUT/$name.pub.json" > "$OUT/$name.pub.log" 2>&1 & p=$!
      else
        port=11811; [ "$mode" = plain ] && port=11812
        sec $se ks $port timeout 25 python3 -s "$HERE/probe.py" sub 9 "$OUT/$name.sub.json" > "$OUT/$name.sub.log" 2>&1 & s=$!
        sec $pe ks $port timeout 25 python3 -s "$HERE/probe.py" pub 8 "$OUT/$name.pub.json" > "$OUT/$name.pub.log" 2>&1 & p=$!
      fi
      wait $s || true; wait $p || true )
    python3 -I -c 'import json,sys
def r(p):
    try: return json.load(open(p))
    except Exception: return {}
a,b=r(sys.argv[2]),r(sys.argv[3]); print("%-34s sent=%s received=%s intact=%s"%(sys.argv[1],a.get("sent"),b.get("received"),b.get("intact")))' "$name" "$OUT/$name.pub.json" "$OUT/$name.sub.json" | tee -a "$OUT/summary.txt"; }
  for size in 100 50000; do
    for prof in default p1200; do pf=default; [ $prof = p1200 ] && pf="$P1200"
      iso plain_nods_${prof}_$size  plain  nods "$pf" $size
      iso secure_nods_${prof}_$size secure nods "$pf" $size
      iso secure_ds_${prof}_$size   secure ds   "$pf" $size
    done
  done
  exit 0
fi
# 3차: (1) 보안 + DS 서버를 도메인 220으로 선언 (2) 보안 + DS 없음에서 maxMessageSize 경계 찾기
if [ "${D5_PROBE_VARIANT:-base}" = limits ]; then
  mk() { local m="$1" f="$OUT/udp_$1.xml"
    python3 -I - "$EXP/candidate/config/fastdds_d2_combined_mtu1200.xml" "$f" "$m" <<'PY'
import sys; s=open(sys.argv[1]).read(); a='<maxMessageSize>1200</maxMessageSize>'; assert s.count(a)==1
open(sys.argv[2],'w').write(s.replace(a,'<maxMessageSize>%s</maxMessageSize>'%sys.argv[3]))
PY
    echo "$f"; }
  run2() { local name="$1" pf="$2" disc="$3" size="$4" port="$5"
    ( if [ "$pf" = default ]; then unset FASTRTPS_DEFAULT_PROFILES_FILE; else export FASTRTPS_DEFAULT_PROFILES_FILE="$pf"; fi
      export PROBE_BYTES=$size
      one() { local e="$1"; shift
        if [ "$disc" = ds ]; then sec "$e" ks $port "$@"; else env ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$SEC/ks" ROS_SECURITY_ENCLAVE_OVERRIDE="$e" "$@"; fi; }
      one /probe/sub timeout 25 python3 -s "$HERE/probe.py" sub 9 "$OUT/$name.sub.json" > "$OUT/$name.sub.log" 2>&1 & s=$!
      one /probe/pub timeout 25 python3 -s "$HERE/probe.py" pub 8 "$OUT/$name.pub.json" > "$OUT/$name.pub.log" 2>&1 & p=$!
      wait $s || true; wait $p || true )
    python3 -I -c 'import json,sys
def r(p):
    try: return json.load(open(p))
    except Exception: return {}
a,b=r(sys.argv[2]),r(sys.argv[3]); print("%-34s sent=%s received=%s intact=%s"%(sys.argv[1],a.get("sent"),b.get("received"),b.get("intact")))' "$name" "$OUT/$name.pub.json" "$OUT/$name.sub.json" | tee -a "$OUT/summary.txt"; }
  for m in 0 1200; do
    DS_MAX_MESSAGE=$m DS_DOMAIN_ID=220 python3 -I "$HERE/ds_secure_xml.py" "$SEC/ds_sec_$m.xml" 127.0.0.1 $((11900 + (m>0))) "$SEC/ks/enclaves/probe/server" >> "$OUT/ds_xml.log"
    env -u FASTRTPS_DEFAULT_PROFILES_FILE fast-discovery-server -i 0 -x "$SEC/ds_sec_$m.xml" > "$OUT/ds_secure_d220_$m.log" 2>&1 & PIDS+=($!)
  done
  sleep 1.5
  run2 secure_ds220_default_100   default ds 100   11900
  run2 secure_ds220_default_50000 default ds 50000 11900
  run2 secure_ds220_p1200_100     "$EXP/candidate/config/fastdds_d2_combined_mtu1200.xml" ds 100 11901
  for m in 1400 2000 4000 8000 16000 65500; do
    f=$(mk $m); run2 secure_nods_max${m}_100 "$f" nods 100 0; run2 secure_nods_max${m}_50000 "$f" nods 50000 0
  done
  exit 0
fi
#        이름                      발행 enclave        ks        포트   수신 enclave          ks        포트
case_run A_plain_control          none               ks        11812  none                 ks        11812
case_run B_secure_both            /probe/pub         ks        11811  /probe/sub           ks        11811
case_run C_unauth_subscriber      /probe/pub         ks        11811  none                 ks        11811
case_run D_unauth_publisher       none               ks        11811  /probe/sub           ks        11811
case_run E_other_ca_publisher     /probe/pub         other_ca  11811  /probe/sub           ks        11811
case_run F_noperm_subscriber      /probe/pub         ks        11811  /probe/noperm_sub    ks        11811
case_run G_noperm_publisher       /probe/noperm_pub  ks        11811  /probe/sub           ks        11811
case_run H_missing_enclave        /probe/does_not_exist ks     11811  /probe/sub           ks        11811
case_run I_secure_clients_plain_server /probe/pub    ks        11812  /probe/sub           ks        11812
echo "keystore_removed_on_exit" >> "$OUT/summary.txt"
