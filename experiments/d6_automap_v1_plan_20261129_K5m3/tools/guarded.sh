#!/usr/bin/env bash
# 시험 실행 보호(source 전용). 왜: s06에서 부하 루프 24개가 실행 종료 뒤 약 2시간 남았다(timeout 래퍼만 KILL).
# 보장: 시험의 모든 프로세스를 **전용 PID namespace**에서 돌린다. namespace의 첫 프로세스가 끝나면(정상 종료·예외·시간 초과·신호·
#       실행기 사망) 커널이 남은 자식·손자·setsid한 프로세스까지 모두 SIGKILL한다.
#   - 실행기 사망·신호: 생존 파이프가 닫혀 namespace의 첫 프로세스(ns_init.sh)가 끝난다(pdeathsig는 user namespace 진입 때 지워진다).
#   - 시간 초과: timeout -s KILL <한도> → unshare 종료 → --kill-child.
#   - 동시 실행 금지: 같은 사용자의 D5 시험끼리 flock(다른 에이전트의 시험은 막지 못하며 '경합'으로 기록만 한다).
#   - 자원 기록: tools/host_resources.py가 namespace 밖에서 CPU·RAM·GPU를 1 s마다 남긴다.
# 사용: guarded_run <출력 폴더> <한도 s> <unshare 플래그(-rn 등)> <명령...>   → 명령의 종료 코드
guarded_run() {
  local out="$1" limit="$2" flags="$3"; shift 3
  local tools; tools="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  exec 9> "/tmp/d5-testbench-$(id -u).lock"
  if ! flock -n 9; then echo "다른 D5 시험이 실행 중(잠금) — 시작하지 않음" >&2; return 75; fi
  # 생존 파이프: fd 7(쓰기 끝)은 이 셸만 가진다. 셸이 죽거나 닫으면 namespace 안의 ns_init가 EOF를 받는다.
  local fifo; fifo="$(mktemp -u "/tmp/d5-guard-XXXXXXXX")"; mkfifo -m 600 "$fifo"; exec 7<> "$fifo"
  trap 'echo "GUARD: 신호 수신 → 시험 중단" >&2; exec 7>&-' INT TERM HUP
  python3 -I "$tools/host_resources.py" "$out" 7>&- 9>&- & local mon=$!
  sleep 0.3
  env --default-signal=INT,QUIT timeout -s KILL "$limit" unshare "$flags" --pid --fork --kill-child --mount-proc "$tools/ns_init.sh" "$@" 8< "$fifo" 7>&- 9>&- &
  local g=$! rc
  # [Claude-05 A3] 파일 삭제 금지(사용자 규칙): 생존 파이프는 지우지 않고 경로만 남긴다(/tmp는 재부팅 때 비워진다).
  sleep 0.2; echo "GUARD: fifo kept $fifo" >> "$out/runner.log"
  while :; do wait "$g"; rc=$?; kill -0 "$g" 2>/dev/null || break; done     # 신호로 wait가 끊기면 다시 기다린다
  wait "$g" 2>/dev/null; local rc2=$?; [ "$rc2" != 127 ] && rc=$rc2
  exec 7>&-
  trap - INT TERM HUP
  kill -INT "$mon" 2>/dev/null; wait "$mon" 2>/dev/null
  flock -u 9
  [ "$rc" = 137 ] && echo "GUARD: 시간 초과 또는 강제 종료(rc=137)" | tee -a "$out/runner.log"
  return $rc
}
