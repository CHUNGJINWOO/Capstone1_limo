#!/usr/bin/env bash
# [v6s2] eval_v2.py의 네 부분을 각각 전용 netns에서 실행한다(오프라인 계산, 공용 잠금 불필요, CPU 0-7·nice).
# 사용: run_eval.sh <태그> <part...>     자료 목록은 아래(개발 자료만; Claude-06의 분리 자료는 열지 않는다).
set -u
TAG=${1:?태그}; shift
E=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$E/../../../.." && pwd); cd "$REPO"   # E는 디렉터리 이동 전에 구한다(r1은 이 순서 오류로 실행 실패)
O=local_data/robot_originals_20261122/limo-real-auto-mapping__202611; R=local_data/raw_results/limo_runs
F5=""; for r in f5_175541 f5_180325 f5_180732 f5_190834; do F5="$F5 $R/20261130_field_192001/data/$r/run/edge_bag"; done
SET=""; for r in 13_run_001 13_run_004 13_run_005 13_run_006 13_run_007 13_run_008 13_run_009 13_run_010 13_run_011 13_run_012 13_run_016 13_run_019 13_run_020 18_run_003; do SET="$SET $O$r/bag"; done
SET="$SET ${O}18_run_004_bag_recovered_copy/bag local_data/raw_results/real_limo_depth_map_deploy_20261118_01/20261118_run_001_verified/bag"
DRV=""; for r in auto_map_01 auto_map_02 auto_map_full_02 auto_map_full_03 auto_map_resumed locked_verify; do DRV="$DRV $R/20261119_$r/rosbag"; done
set +u; source /opt/ros/humble/setup.bash; set -u
for p in "$@"; do
  case $p in 1) args="--assume $F5 --bags $SET";; 2|3) args="--bags $SET $DRV";; 4) args="";; esac
  out="$E/${TAG}_part$p.txt"; [ ! -e "$out" ] || { echo "있음: $out"; continue; }
  echo "$(date +%T) part$p 시작"
  nice -n 10 taskset -c 0-7 unshare -rn bash -c 'ip link set lo up; exec python3 -s -B "$0" "$@"' "$E/eval_v2.py" --part $p $args 2> "$E/${TAG}_part$p.err" | grep --line-buffered -v '^\[INFO\]\|^\[WARN\]\|^\[ERROR\]' > "$out"
  echo "$(date +%T) part$p rc=${PIPESTATUS[0]}"
done
