#!/usr/bin/env bash
# 시험 PID namespace의 첫 프로세스. 명령을 돌리고, 명령이 끝나거나 **실행기가 사라지면**(fd 8의 파이프가 EOF) 종료한다.
# 첫 프로세스가 끝나면 커널이 namespace의 모든 프로세스를 SIGKILL한다. 실행기는 파이프에 아무것도 쓰지 않는다.
env --default-signal=INT,QUIT "$@" 8<&- & c=$!
( read -r -u 8 _ ) & w=$!
wait -n "$c" "$w"
if kill -0 "$c" 2>/dev/null; then echo "GUARD: 실행기가 사라졌거나 중단을 요청함 → namespace 종료" >&2; exit 137; fi
wait "$c"; exit $?
