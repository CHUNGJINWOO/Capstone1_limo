# LIMO(Edge) → 노트북: 신선도 토큰과 게이트 상태. 노트북은 받은 token을 다음 명령의 echo_token에 넣는다.
uint64 token             # 단조 증가 카운터(값 자체에 시각 정보 없음; 송신 시각은 LIMO 내부 표에만 있다)
uint32 generation        # 현재 세대
uint64 session_id        # 현재 활성 세션 (없으면 0)
uint8 state              # EdgeGate 상태 코드 (edge_gate_core.hpp의 State)
string reason            # 마지막 거부/정지 사유 (사람이 읽는 용도)
