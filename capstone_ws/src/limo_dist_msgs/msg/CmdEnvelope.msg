# 노트북(Central) → LIMO(Edge) 속도 명령 봉투(envelope).
# Twist 하나만으로는 "어느 세션의, 몇 번째, 얼마나 신선한" 명령인지 알 수 없어 네트워크 지연·재전송·재연결 뒤의
# 오래된 명령을 거를 수 없다. 아래 필드가 그 판단 근거다. 판정은 전부 LIMO 로컬 단조 시계로만 한다.
uint64 session_id        # 노트북 제어 세션 ID (프로세스 시작마다 새 난수)
uint32 generation        # LIMO가 OpenSession에서 발급한 세대. 재연결·장애 해제마다 증가
uint64 seq               # 세션 안에서 단조 증가하는 순서 번호. 같거나 작으면 중복·역순으로 폐기
uint64 echo_token        # 노트북이 마지막으로 받은 EdgeHeartbeat.token. LIMO는 이 토큰을 언제 보냈는지 알기 때문에
                         # (지금 - 토큰 송신 시각) = 명령 나이의 상한 (LIMO→노트북→LIMO 왕복 포함, 시계 동기 불필요)
uint64 nonce             # 세션 무장(arm) 첫 명령에만 사용: OpenSession 응답의 nonce를 그대로 돌려준다
uint32 ttl_ms            # 송신자가 요구하는 유효기간 [ms]. LIMO는 min(ttl_ms, 로컬 상한)을 적용
builtin_interfaces/Time issued_at  # 노트북 시계 기준 생성 시각 — 기록·진단용. 판정에 쓰지 않는다(시계 동기 불확실)
uint8 SOURCE_NAV2=1
uint8 SOURCE_MANUAL=2
uint8 SOURCE_RECOVERY=3
uint8 source
geometry_msgs/Twist twist  # 요청 속도 [m/s, rad/s], base_link 기준
