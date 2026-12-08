#!/usr/bin/env bash
# o2(원점 단독)와 r3(복구 전체)의 오프라인 회귀(ROS 노드·DDS 없음, ROS 라이브러리 import만). 사용: run_o2_r3_tests.sh
# Claude-06·다른 비교 시험이 없고 Claude-03이 허용한 뒤에만 실행한다. 로그 폴더는 새로 만들며 덮어쓰지 않는다.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; Q="$(dirname "$HERE")"
T="${CKPT_TMP:-$(mktemp -d)}"; STAMP="$(date +%Y%m%dT%H%M%S)"
for pair in o2:tests_o2:s3_origin_o2 r3:tests_r3:s4_restore_r3; do
  IFS=: read -r name dir cand <<< "$pair"
  L="$Q/logs/${name}_$STAMP"; [ ! -e "$L" ] || exit 3; mkdir -p "$L"
  ( cd "$HERE" && find "$dir" "$cand/work/candidate/central" -type f -name '*.py' ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$L/inputs.sha256"
  for f in "$HERE/$dir"/test_*.py; do
    n="$(basename "$f" .py)"; extra=()
    [ "$n" = test_checkpoint_launch_v3e ] && extra=("$HERE/$cand/work/candidate")
    env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 CKPT_TMP="$T" TMPDIR="$T" \
      nice -n 19 timeout --kill-after=5 150 bash -c 'set +u; source /opt/ros/humble/setup.bash; exec "$@"' x python3 -s -B "$f" "${extra[@]}" > "$L/$n.log" 2>&1
    echo "$name $n rc=$? $(grep -E '^Ran |^OK|^FAILED' "$L/$n.log" | tr '\n' ' ')" | tee -a "$L/summary.txt"
  done
  echo "$L"
done
