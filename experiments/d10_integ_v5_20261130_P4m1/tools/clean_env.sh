#!/usr/bin/env bash
# 빌드·시험 자식 프로세스에 허용한 환경변수만 넘긴다. 사용: clean_env.sh <명령> [인자...]
# 왜 필요한가: colcon은 빌드 명령마다 셸 환경 전체를 log/*/events.log와 build/*/colcon_command_prefix_*.env에 기록한다.
#   AI 에이전트·IDE가 주입한 세션 토큰·계정 식별자·이메일이 산출물에 남는다(D5에서 확인). 기록 뒤에 지우는 것보다 처음부터
#   넘기지 않는 편이 확실하다.
# 원칙: 거부 목록(token 이름 나열)이 아니라 **허용 목록**. 목록에 없는 변수는 이름을 몰라도 전달되지 않는다.
#   허용: 실행에 필요한 기본 변수와, 시험 실행기가 쓰는 D5_* 설정값. 인증에 쓰이는 값은 어떤 이름이든 넣지 않는다.
# PATH는 호출자 것을 그대로 쓰지 않고 시스템 경로만 준다(에이전트가 추가한 경로를 배제). ROS 환경은 실행 스크립트가 source한다.
set -euo pipefail
keep=()
for name in HOME USER LOGNAME LANG LC_ALL TERM XDG_RUNTIME_DIR TMPDIR; do
  [ -n "${!name:-}" ] && keep+=("$name=${!name}")
done
while IFS= read -r name; do
  case "$name" in
    *TOKEN*|*SECRET*|*KEY*|*PASSWORD*|*AUTH*) continue;;   # D5_ 접두라도 비밀로 보이는 이름은 제외
    D5_*) keep+=("$name=${!name}");;
  esac
done < <(compgen -e)
# Gazebo 서버의 센서 렌더링은 X 표시 연결이 필요할 수 있다. 시험 실행기가 D5_PASS_DISPLAY=1로 명시한 경우에만 전달한다
# (XAUTHORITY는 쿠키 '파일 경로'이며 값 자체가 아니다). 빌드에는 쓰지 않는다.
if [ "${D5_PASS_DISPLAY:-0}" = 1 ]; then
  for name in DISPLAY XAUTHORITY; do [ -n "${!name:-}" ] && keep+=("$name=${!name}"); done
fi
exec env -i "${keep[@]}" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin D5_CLEAN_ENV=1 "$@"
