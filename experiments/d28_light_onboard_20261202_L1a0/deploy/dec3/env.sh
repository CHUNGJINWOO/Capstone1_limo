# 12-03 현장 시험 공통 설정(노트북). 각 dec3_*.sh가 source한다. 값은 환경변수로 덮어쓸 수 있다.
# 학습 메모: 맵핑과 NAV는 한 번에 하나만 쓴다. 두 서버·두 Agent 프로파일은 번갈아서만 쓰고(동시에 같은 데이터 폴더를 쓰면 안 된다),
# 하루 동안 데이터 폴더 하나(D3DATA)를 계속 쓴다: 오늘 저장한 지도가 NAV 서버에도 바로 보이도록(복사본을 쓰면 새 지도가 안 보인다).
D3_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"          # d28_light_onboard_… 폴더
LIMO_UNSET='ROBOT_USER@TAILSCALE_IP'                                    # 공개 사본의 자리표시자
LIMO=${LIMO-$LIMO_UNSET}                                                # 빈 값을 직접 주면 빈 값 그대로 두어 검사에서 거부한다
D3DATA=${D3DATA:-$HOME/.local/share/limo_fleet_dec3}                    # 토큰·secrets·data(fleet.db, map_registry.db, map_store)
PORT=${PORT:-18530}
SRC_DATA=${SRC_DATA:-$HOME/.local/share/limo_fleet_onboard_map4_1202/data}   # 12-02 오후 레지스트리(지도 4건)
MAP_LIMO_DIR=${MAP_LIMO_DIR:-limo_clean_1202/afternoon_1202_1530}       # 맵핑: 오늘 성공한 구성 그대로(웹 bundle4 Agent)
NAV_LIMO_DIR=${NAV_LIMO_DIR:-limo_clean_1202/nav_1202_2115}             # 자율주행: 통합 묶음(웹 bundle5 Agent)
TOKEN_CFG=${TOKEN_CFG:-limo_dec3}                                       # LIMO의 ~/.config/<TOKEN_CFG>/agent-limo.token
D3RUN="${D3DATA}_run"                                                  # 서버·터널 pid·로그(토큰 폴더 밖: issue가 새 폴더를 요구한다)
DRY_RUN=${DRY_RUN-0}                                                    # 1이면 실행하지 않고 명령만 보여 준다
# 0·1이 아닌 값(true, yes, 빈 값 등)은 일반 실행으로 넘어가지 않고 여기서 끝낸다.
case "$DRY_RUN" in 0|1) ;; *) echo "DRY_RUN 값은 0 또는 1이어야 합니다. 아무것도 실행하지 않았습니다." >&2; exit 8 ;; esac
run() { if [ "$DRY_RUN" = 1 ]; then printf 'DRY: %s\n' "$*"; else "$@"; fi; }
# 배포 대상 형식 검사(ssh·scp를 부르기 전에). 허용: [계정@]호스트 — 호스트 이름, ssh 별칭, IPv4.
# ssh와 scp에 같은 문자열을 쓰므로 ':'(포트·경로·IPv6)는 받지 않는다. 그런 대상은 ~/.ssh/config의 별칭으로 지정한다.
# 마디가 모두 숫자(10진·0x)인 호스트는 숫자형 주소로 보고 점으로 나눈 네 마디 IPv4(0~255, 앞자리 0 없음)만 받는다.
# 3마디·5마디·정수 하나·8/16진 표기는 연결 도구가 다른 주소로 해석할 수 있어 거부한다.
# 형식이 맞아도 배포 승인·현장 안전 조건을 확인한 것은 아니다.
limo_target_ok() {
  local LC_ALL=C user='[A-Za-z0-9_][A-Za-z0-9_.-]*' host='[A-Za-z0-9_]([A-Za-z0-9_.-]*[A-Za-z0-9_])?[.]?'
  [ "$DRY_RUN" = 1 ] && [ "$LIMO" = "$LIMO_UNSET" ] && return 0      # 대상 없이 보는 DRY_RUN 미리보기
  case "$LIMO" in *ROBOT_USER*|*TAILSCALE_IP*|*..*) return 1 ;; esac
  [[ "$LIMO" =~ ^($user@)?$host$ ]] || return 1
  local name=${LIMO##*@} number='(0[xX][0-9A-Fa-f]*|[0-9]+)' octet='(25[0-5]|2[0-4][0-9]|1[0-9][0-9]|[1-9]?[0-9])'
  if [[ "${name%.}" =~ ^$number([.]$number)*$ ]]; then
    [[ "$name" =~ ^$octet([.]$octet){3}$ ]] || return 1
  fi
}
