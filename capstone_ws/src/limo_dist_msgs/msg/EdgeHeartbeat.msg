# LIMO(Edge) → 노트북: 신선도 토큰과 게이트 상태. 노트북은 받은 token을 다음 명령의 echo_token에 넣는다.
uint64 token             # 단조 증가 카운터(값 자체에 시각 정보 없음; 송신 시각은 LIMO 내부 표에만 있다)
uint32 generation        # 현재 세대
uint64 session_id        # 현재 활성 세션 (없으면 0)
uint8 state              # EdgeGate 상태 코드 (edge_gate_core.hpp의 State)
string reason            # 마지막 거부/정지 사유 (사람이 읽는 용도)
# ---- 2026-11-26 추가(끝에 덧붙임; 위 필드의 이름·순서·타입·값은 그대로) -------------------------------------------------
# 이 인스턴스(Edge 프로세스)의 부팅 식별자. 재시작하면 바뀐다 → 이전 부팅 대상의 승인·세션을 구별한다.
uint64 boot_id
# 정지 세대. 정지 이벤트(타임아웃·입력 정지·래치·ARMED 유휴·로컬 reset)마다 증가한다. 승인은 이 값에 묶여 있어서
# 증가하면 소멸한다. 승인 발급자는 이 값을 읽어 ApproveDrive 요청에 그대로 실어야 한다.
uint32 fault_epoch
# 지금 유효한 주행 승인이 있는가(비영 속도 수락 조건). 승인은 정지·새 세션·유효기간 만료·철회 때 false가 된다.
bool approved
# 지금까지 수락된 가장 큰 승인 번호(재사용 금지 기준). 다음 승인은 이보다 커야 한다.
uint64 approval_epoch
# 마지막 정지의 원인 분류(진단·세션 재개설 판단용). 값은 아래 CAUSE_*.
uint8 cause
# state 코드표(= limo_dist_edge::State, 값 불변. CP-G03)
uint8 STATE_BOOT_STOPPED=0
uint8 STATE_SESSION_PENDING=1
uint8 STATE_ARMED=2
uint8 STATE_DRIVING=3
uint8 STATE_TIMEOUT_STOPPED=4
uint8 STATE_FAULT_LATCHED=5
uint8 CAUSE_NONE=0
uint8 CAUSE_COMMS=1
uint8 CAUSE_SAFETY=2
