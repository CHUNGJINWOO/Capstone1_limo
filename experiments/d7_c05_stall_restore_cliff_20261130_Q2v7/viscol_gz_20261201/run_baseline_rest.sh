#!/usr/bin/env bash
# [Claude-05 12-01 23:3x] A안 월드 기준선 일괄 실행(GAZEBO_RESUME_PLAN ②·③). 사용: run_baseline.sh <새 배치 이름>
# 순서: ② Depth 끔 long 2회(문 통과해야 계속) → ③ 켬 long·켬 lowboxes·끔 long을 번갈아(총 15회).
# run마다 시험 잠금을 잡고 놓는다(run_once.sh). 실패·중단 run은 지우지 않는다.
# 중단: batch/<이름>.stop 파일을 만들면 다음 run을 시작하지 않는다. 지금 run까지 멈추려면 그 run의 'timeout -s INT' 프로세스에 SIGINT.
set -u
NAME="${1:?배치 이름}"; HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE" || exit 3
[[ $NAME =~ ^[a-z0-9]+$ ]] || exit 2
B="batch/$NAME"; [ ! -e "$B.log" ] || { echo "이미 있는 배치: $NAME" >&2; exit 3; }; mkdir -p batch results
WORLD="$(realpath ../world_viscol_1201/sim/office_limo_viscol.world)"
SHA=d0b6dcbda799e401
export D5_SCAN_220=1 D5_NUDGE=1 D5_AUTOMAP_RESET=1 D5_GZ_NVIDIA=1 D5_RECORD_SCAN=1 D5_GZ_WORLD="$WORLD"
log() { echo "$(date '+%H:%M:%S') $*" | tee -a "$B.log"; }
n=0; INVALID=0
one() {                                      # one <조건: off_long|on_long|on_low> <반복> <gate: 0|1>
  local cond="$1" rep="$2" gate="$3" tries=0 id rc
  while :; do
    [ ! -e "$B.stop" ] || { log "STOP 파일: 중단"; exit 0; }
    n=$((n+1)); id="${NAME}$(printf %02d $n)_${cond}_r${rep}"
    log "START $id"
    case "$cond" in
      off_long) D5_DEPTH=0 bash run_once.sh "$id" long 240 600 > "$B.$id.out" 2>&1 ;;
      on_long)  D5_DEPTH=1 D5_BOX_HEIGHT=0.08 bash run_once.sh "$id" long 240 600 > "$B.$id.out" 2>&1 ;;
      on_low)   D5_DEPTH=1 D5_BOX_HEIGHT=0.08 D5_OBSTACLE_WATCH_S=30 bash run_once.sh "$id" lowboxes 150 900 > "$B.$id.out" 2>&1 ;;
    esac
    rc="$(sed -n 's/^rc=//p' "console/$id/post.txt" 2>/dev/null | head -1)"
    log "END $id rc=${rc:-none}"
    if [ "${rc:-}" = 75 ] && [ $tries -lt 3 ]; then tries=$((tries+1)); log "잠금 대기 초과: 다시"; continue; fi
    break
  done
  [ -f "runs/$id/result_automap.json" ] || { log "결과 파일 없음(시작 실패) → 배치 중단"; exit 1; }
  grep -q "^leftover_after=0$" "console/$id/post.txt" || { log "잔류 프로세스 → 배치 중단"; exit 1; }
  grep -q "^gz_world=$WORLD gz_world_sha256=$SHA" "runs/$id/env.txt" || { log "월드 기록 불일치 → 배치 중단"; exit 1; }
  OMP_NUM_THREADS=1 timeout 300 nice -n 19 python3 -s -B run_report.py "results/rep_$id.json" "runs/$id" >> "$B.report.txt" 2>&1 \
    || log "run_report 실패 $id"
  local verdict
  verdict="$(python3 -I - "results/rep_$id.json" <<'PY'
import json,sys
try:
    r=json.load(open(sys.argv[1]))[0]
except Exception as e:
    print('NO_REPORT'); raise SystemExit
bad=[]
if not r['record']['complete']: bad.append('RECORD')
if r['tilt']['status']!='CLEAR': bad.append('TILT_'+r['tilt']['status'])
if r['lidar']['status']!='PASS': bad.append('LIDAR_'+r['lidar']['status'])
w=r.get('walls') or {}
if 'sim' not in w or w['sim']['status']=='DATA_INVALID': bad.append('WALLS_INVALID')
if (r.get('bag') or [''])[0].split()[:1]!=['BAG_CLOSED']: bad.append('BAG')
print(' '.join(bad) or 'VALID')
PY
)"
  log "VALIDITY $id $verdict"
  if [ "$verdict" != VALID ]; then
    INVALID=$((INVALID+1))
    [ "$gate" = 0 ] || { log "② 문 불통과 → 배치 중단"; exit 1; }
    [ $INVALID -lt 3 ] || { log "무효 run 3회 → 배치 중단(원인 확인)"; exit 1; }
  fi
}
log "BATCH $NAME world=$WORLD"
# [12-02 00:3x] 배치 vb(vb01~06 완료, vb07 중단·무효)의 남은 9회만 같은 설정·순서로 이어서 돌린다. ② 문은 vb01·02로 통과했다.
one on_low 2 0
one off_long 4 0
for r in 3 4 5; do
  one on_long "$r" 0
  one on_low "$r" 0
  [ "$r" = 3 ] && one off_long 5 0
done
log "BATCH_DONE invalid=$INVALID"
