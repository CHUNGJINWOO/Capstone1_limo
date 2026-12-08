# Rust R2 — `limo_link` 비동기 제어 링크 (Tokio + Zenoh), 2026-11-26

## 무엇을 만들었나 (코드: `rust/crates/limo_link/`)
- `frame.rs`: 링크 프레임 `LLK1` 4종(Open, Grant, Hb, Cmd) — 고정 길이 + CRC32, 길이·매직·종류·CRC를 먼저 검사.
- `edge_mock.rs`: **시험용** Edge 판정기(실제 C++ Edge Command Gate 규칙 일부 흉내: 세션·세대·nonce 재무장, Edge 시계 기준 token 나이 ≤250 ms, TTL ≤250 ms, seq 증가, 2 s 무명령 시 새 세션 필요 래치, TTL 경과 시 출력 0). 모터 미연결.
- `lib.rs`: `run_central`(세션 클라이언트 액터: heartbeat 수신 → `limo_session::Session`으로 봉투 생성 → Zenoh 발행, 링크 상실 시 세션 폐기·복구 시 새 세션), `run_edge`(모의 판정기 비동기 실행), `peer_config`(피어 모드, 멀티캐스트 탐색 끔, 지정 엔드포인트만).
- `bin/limo_link_probe.rs`: 가상망 시험 실행 파일(edge/central, 요약 JSON + 사건 JSONL).
- 의존성 기록: `docs/design/distributed/RUST_R2_DEPENDENCIES.md`, 원자료 `deps/`.

## 개발 중 발견·수정한 결함 (루프백 시험 반복으로 발견)
1. **Grant가 첫 heartbeat보다 먼저 도착하면 즉시 링크 상실로 오판**(last_hb=None → silent). 6회 중 2회 재현. 수정: 상실 판정 기준 시각 = max(마지막 heartbeat, Grant 시각).
2. **Grant 직전에 보낸 이전 세대 heartbeat가 Grant 뒤 도착하면 "세대 불일치"로 세션을 다시 엶**(경쟁). 수정: Hb·Grant에 Edge `boot` ID 추가 → 같은 boot의 낮은 세대 heartbeat는 무시(`stale_hb_ignored`), 다른 boot(재시작)나 높은 세대(다른 클라이언트)는 세션 재개설.
수정 후 `limo_link` 시험 20회 + 10회 반복 실패 0(`logs/build_test.log`). 경쟁 2는 루프백에서 결정적으로 재현하는 시험이 없다(남은 한계).

## 검증 상태
| 항목 | 상태 | 증거 |
|---|---|---|
| fmt·clippy(-D warnings)·워크스페이스 시험 20/20 | 확인 | `logs/build_test.log` |
| 프레임 비트 반전·잘림 전부 거부, 모의 판정 규칙 | 단위 시험 | `frame.rs`, `edge_mock.rs` 시험 |
| 루프백 Zenoh: 세션 무장·명령 흐름 / 입력 정지 시 명령 중단 / Edge 강제 종료 감지·재시작 후 새 세션 | 통합 시험(같은 프로세스, 127.0.0.1) | `tests/link_loopback.rs` |
| 가상망(netns+netem) 6조건 × 3회, 전부 성공 | 확인(가상망, 같은 호스트) | `vnet_link/SUMMARY.md`, `vnet_link/runs.json` |
| C++ Edge Gate·ROS와 상호 운용 | **미검증**(ROS↔Zenoh 브리지 미구성) | — |
| 실차 | **미검증·해당 없음**(이 모듈은 실차 안전 계층의 대체가 아님) | — |

## 가상망 결과 요약 (`vnet_link/SUMMARY.md`, 3회 평균±표준편차, 20 s/회, 명령 20 Hz·TTL 200 ms·상실 판정 300 ms)
- 정상: 거부 0, Edge 시계 token 나이(왕복+대기) p99 8.2 ms. 지연 20±5 ms: p99 76 ms, 거부 0.
- 손실 5 %: token 나이 max 158 ms, 유효 명령 간격 최대 186±105 ms — 1/3회에서 306 ms 공백 → **TTL(200 ms) 만료로 출력 0이 한 번 끼어듦**(r3). 20 Hz·TTL 200 ms 조합은 5 % 손실에서 짧은 정지가 생길 수 있다(안전 방향, 주행 매끄러움과의 절충 — 실차 값 결정 전 고려).
- 단절 1 s / 3 s: Central 상실 판정 1회 → 복구 후 새 세션(Grant 2회). **단절→Edge 출력 0: 159±0.4 / 158.7±0.6 ms**(마지막 유효 명령 + TTL 200 ms 경계 안). **복구→출력 재개: 150±2.5 / 148.5±0.4 ms**(heartbeat 감지·Open·Grant·0 명령 재무장 포함).
- **백로그 관찰**: 단절 직후 Central이 상실을 판정하기 전(≤300 ms) 보낸 명령 약 6개가 TCP 재전송으로 복구 뒤 늦게 도착 → Edge가 전부 거부(1 s: TokenStale, 3 s: NewSessionRequired). `CongestionControl::Drop`이어도 이미 TCP 소켓에 들어간 데이터는 늦게 전달된다 → **Edge 쪽 신선도 검사가 필수**라는 근거.
- 지연+손실+단절 복합: 상실 판정 1.3회, Grant 3.3회(손실로 heartbeat 공백 >300 ms가 추가 상실 판정 유발), 복구→재개 916±574 ms, 단절→0 191±11 ms.
- 한계: 같은 호스트 가상망(veth+netem). 실제 Wi-Fi·Tailscale·LIMO CPU, C++ Edge Gate와의 상호 운용, ROS 경로는 미검증.
