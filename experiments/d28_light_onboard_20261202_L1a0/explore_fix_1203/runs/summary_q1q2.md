| 지도 | 마찰 가정 | 설정 | 실행 | 완료 | 시간 s | 면적 m² | m²/분 | 평균 m/s | 정지 비율 | 회전 명령 성공/실패 | 목표 변경(>1m) | A→B→A | 계획 실패 | 도달불가 반복 | 진행 실패 | 복구 spin | backup | 접촉 | 최소 간격 m | 감시 정지 | 30s 뒤 래치 | 헛회전 창 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| floor | 0.0 | A | q1_1a | False | 364.4 | 69.24 | 10.94 | 0.1138 | 0.008 | 47/0 | 17 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 0.105 | 1 | 0 | 0 |
| floor | 0.0 | B | q1_1a | True | 229.9 | 70.14 | 17.57 | 0.1119 | 0.017 | 32/0 | 10 | 0 | 2 | 1 | 0 | 0 | 0 | 0 | 0.099 | 1 | 0 | 0 |
| floor | 0.0 | base | q2_1a | False | 363.2 | 67.42 | 10.67 | 0.0952 | 0.022 | 91/0 | 30 | 13 | 0 | 0 | 6 | 1 | 0 | 0 | 0.097 | 0 | 0 | 2 |
| floor | 0.2 | A | q1_1a | False | 363.4 | 69.64 | 11.03 | 0.109 | 0.008 | 67/0 | 15 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0.102 | 2 | 0 | 0 |
| floor | 0.2 | A | q1_2b | True | 176.8 | 67.2 | 21.85 | 0.0954 | 0.062 | 38/0 | 11 | 1 | 4 | 3 | 0 | 1 | 0 | 0 | 0.008 | 0 | 0 | 0 |
| floor | 0.2 | B | q1_1b | True | 221.0 | 64.09 | 16.64 | 0.1036 | 0.032 | 37/0 | 11 | 2 | 1 | 0 | 0 | 0 | 0 | 0 | 0.161 | 0 | 0 | 0 |
| floor | 0.2 | B | q2_1b | False | 361.8 | 67.66 | 10.75 | 0.0751 | 0.326 | 34/30 | 9 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 0.117 | 1 | 0 | 1 |
| floor | 0.2 | base | q1_1a | False | 363.1 | 39.53 | 6.07 | 0.0204 | 0.702 | 58/199 | 20 | 2 | 1 | 0 | 22 | 3 | 3 | 0 | 0.131 | 0 | 0 | 0 |
| floor | 0.2 | base | q2_1c | False | 360.7 | 60.15 | 9.54 | 0.0447 | 0.524 | 46/151 | 30 | 9 | 0 | 0 | 17 | 2 | 2 | 0 | 0.0 | 0 | 0 | 0 |
| room | 0.2 | A | q2_1d | True | 54.6 | 25.72 | 25.05 | 0.0673 | 0.145 | 17/0 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0.019 | 0 | 0 | 0 |
| room | 0.2 | A | q2_2b | True | 48.7 | 25.62 | 27.95 | 0.0694 | 0.163 | 15/0 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0.043 | 0 | 0 | 0 |
| room | 0.2 | B | q1_1a | True | 90.8 | 29.65 | 17.66 | 0.0793 | 0.11 | 17/0 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0.115 | 1 | 0 | 0 |
| room | 0.2 | B | q2_1b | True | 79.3 | 29.47 | 20.08 | 0.0895 | 0.087 | 11/0 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0.069 | 8 | 0 | 0 |
| room | 0.2 | base | q1_2a | False | 242.9 | 25.01 | 5.45 | 0.0233 | 0.621 | 48/123 | 12 | 1 | 2 | 1 | 14 | 2 | 2 | 2 | 0.0 | 0 | 0 | 0 |
| room | 0.2 | base | q2_1b | False | 243.5 | 14.33 | 2.81 | 0.007 | 0.848 | 31/168 | 12 | 2 | 0 | 0 | 17 | 2 | 2 | 0 | 0.142 | 0 | 0 | 0 |

유효 15, 무효 20
- 무효 q1_floor_db0.0_base_1a STARTUP_LATCH depth:STALE,motion:STALE
- 무효 q1_floor_db0.2_A_2a NOT_READY:NORMAL [] nav2_active=False
- 무효 q1_floor_db0.2_B_1a NOT_READY:LATCHED ['depth:INVALID_DATA'] nav2_active=True
- 무효 q1_floor_db0.2_B_2a STARTUP_LATCH depth:INVALID_DATA
- 무효 q1_floor_db0.2_base_2a STARTUP_LATCH depth:STALE
- 무효 q1_room_db0.2_A_1a STARTUP_LATCH depth:STALE,depth:INVALID_DATA
- 무효 q1_room_db0.2_A_2a NOT_READY:NORMAL [] nav2_active=False
- 무효 q1_room_db0.2_A_2b STARTUP_LATCH scan:STALE,motion:STALE
- 무효 q1_room_db0.2_B_2a STARTUP_LATCH scan:STALE,depth:INVALID_DATA
- 무효 q1_room_db0.2_base_1a NOT_READY:LATCHED ['internal:LOOP_STALL', 'depth:INVALID_DATA'] nav2_active=False
- 무효 q1_room_db0.2_base_1b STARTUP_LATCH scan:STALE,motion:STALE,depth:INVALID_DATA
- 무효 q2_floor_db0.2_B_1a NOT_READY:NORMAL [] nav2_active=False
- 무효 q2_floor_db0.2_base_1a NOT_READY:NORMAL [] nav2_active=False
- 무효 q2_floor_db0.2_base_1b STARTUP_LATCH depth:STALE,motion:STALE
- 무효 q2_room_db0.2_A_1a STARTUP_LATCH depth:INVALID_DATA
- 무효 q2_room_db0.2_A_1b STARTUP_LATCH scan:STALE,motion:STALE,depth:INVALID_DATA
- 무효 q2_room_db0.2_A_1c NOT_READY:NORMAL [] nav2_active=False
- 무효 q2_room_db0.2_A_2a STARTUP_LATCH motion:STALE
- 무효 q2_room_db0.2_B_1a STARTUP_LATCH depth:INVALID_DATA
- 무효 q2_room_db0.2_base_1a STARTUP_LATCH depth:STALE,depth:INVALID_DATA
