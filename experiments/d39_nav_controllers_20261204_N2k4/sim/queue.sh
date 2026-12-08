#!/usr/bin/env bash
# 실행 목록을 한 줄씩 차례로 돌린다(잠금은 run_gz.sh 가 실행마다 잡고 놓는다). 사용: queue.sh <목록 파일>
#   목록 한 줄: <실행 이름> <장면> <yaml> <불감대>.  이미 있는 이름은 건너뛴다(덮어쓰지 않음).
H="$(cd "$(dirname "$0")" && pwd)"; N="$(dirname "$H")"
while read -r name scene cfg db; do
  [ -z "$name" ] && continue; case $name in \#*) continue ;; esac
  [ -e "$N/runs/$name" ] && { echo "SKIP $name"; continue; }
  "$H/run_gz.sh" "$name" "$scene" "$cfg" "$db" > /dev/null 2>"$N/runs/.$name.err" < /dev/null; rc=$?
  echo "DONE $name rc=$rc $(python3 -c "import json,sys;d=json.load(open(sys.argv[1]));print(d.get('error') or ('goal=%s t=%s'%(d.get('goal_status'),d.get('seconds'))))" "$N/runs/$name/result.json" 2>&1 | tail -n1)"
done < "$1"
