# D5 P0-3 `chrony` 기반 시간 동기화 설계 (2026-11-28, 미설치·제안)

> **상태**: 설계 및 템플릿 작성 완료(`config/chrony_central.conf.template`, `config/chrony_edge.conf.template`). 승인 없이 호스트·LIMO에 패키지를 설치하거나 `/etc/chrony/chrony.conf`·시스템 시계를 수정하지 않았다.

## 1. 기존 `systemd-timesyncd`의 부적합 근거 (호스트 실측)
Central 노트북에서 확인한 `timedatectl timesync-status` 실측값:
- 서버: `91.189.91.157 (ntp.ubuntu.com)`, SNTP 클라이언트 전용
- `Poll interval`: `34min 8s`, `Delay`: `283.947ms`, `Jitter`: `39.291ms`, `Root distance`: `21.842ms`, `Offset`: `+9.392ms`
- **결론**: `Root distance + Jitter`만으로도 D3 `Fence` 허용 창(`20 ms`)을 초과하며, 인터넷 차단 시 두 호스트를 서로 맞출 서버 기능이 없고, 큰 오차 시 스텝 보정으로 `NON_MONOTONIC`/`FUTURE`를 유발할 수 있다.

## 2. Central–Edge `chrony` 토폴로지
| 호스트 | 역할 | 설정 템플릿 | 핵심 동작 |
|---|---|---|---|
| Central (`x86_64`) | NTP Client + Server | `config/chrony_central.conf.template` | 외부 NTP 연결 가능 시 Stratum 2/3 추적; 인터넷 불가 시 `local stratum 10` 활성화; `allow 100.64.0.0/10`, `deny all` |
| Edge LIMO (`arm64`) | NTP Client 전용 | `config/chrony_edge.conf.template` | `server <CENTRAL_TAILSCALE_IP> iburst minpoll 2 maxpoll 4`, `port 0` (NTP 서버 포트 닫음) |

### 접근 제한 및 시간 소스 인증
1. **네트워크 계층 최소화**: 템플릿의 넓은 CGNAT 대역(`100.64.0.0/10`)은 배포 시 **등록된 로봇의 고정 Tailscale IP(`/32`) 열거 + `deny all`** 로 축소하고(`chrony_central.conf.template`), Tailscale ACL에서도 `tag:limo → tag:central (UDP/123)`만 허용한다(`cmdallow 127.0.0.1`로 `chronyc` 원격 조작 차단).
2. **NTP 키 인증(선택 강화)**: `keyfile /etc/chrony/chrony.keys`에 256-bit SHA256 대칭키를 두고 `server ... key <id>`로 바인딩할 수 있다.
3. **ROS 2 / 애플리케이션 계층(`SyncMonitor`)**: `chrony` 상태 전달(`ClockHealthReport`)과 양방향 프로브(`ClockProbe`)에 **로봇별 분리 키 기반 HMAC-SHA256 + `robot_id` + `sender_id` + `boot_id` + `central_session_id` + `probe_nonce` + 단조 `seq`** 를 적용하며, SROS2 `Enforce` 환경에서는 DDS 참가자/토픽 ACL과 계층을 분리해 중첩 방어한다.

## 3. 외부 NTP 가용성 · 내부 상대 동기 vs 절대 UTC 구분
- Central의 `chronyc tracking`만으로는 LIMO의 동기 상태를 알 수 없다. 또한 `local stratum 10` 설정 시 외부 인터넷이 끊겨도 `chronyc tracking`은 `Leap status : Normal`을 출력하므로, **`Reference ID`가 `7F7F0101`인지 검사**하지 않으면 외부 미동기 상태를 정상 UTC 동기로 오인한다.
- `chrony_parser.py`의 `SyncMode` 분류:
  1. `UNSYNCED`: `Leap status != Normal`, `RefID == 00000000`, `Stratum` 0 또는 16 이상, `Ref time` 만료.
  2. `INTERNAL_RELATIVE`: `RefID == 7F7F0101` (Central `local` 모드 동작 중). 두 호스트 간 **상대 오차 20 ms 이내 제어는 가능**하나 절대 UTC 시각은 보증하지 않음을 로그·UI·판정에 명시. (`allow_internal_relative=False` 정책이면 즉시 차단)
  3. `EXTERNAL_UTC`: `RefID ∉ {00000000, 7F7F0101}` 및 유효 Stratum.

## 4. `chronyc -c tracking` 공식 의미 (chrony 4.2 `client.c` 검증)
`chrony 4.2-2ubuntu2.1` 공식 소스(`client.c` `process_cmd_tracking` + `print_report` CSV 분기) 기준 **정확히 14열**:
- `[0] Reference ID`, `[1] Ref IP/Name`, `[2] Stratum`, `[3] Ref time (epoch s)`, `[4] System time (s, true - sys; 느리면 +, 빠르면 -)`, `[5] Last offset (s)`, `[6] RMS offset (s)`, `[7] Frequency (ppm)`, `[8] Residual freq (ppm)`, `[9] Skew (ppm)`, `[10] Root delay (s)`, `[11] Root dispersion (s)`, `[12] Update interval (s)`, `[13] Leap status`.
- **추정값 vs 실제 보정 상태 구분**: `Last offset`/`Frequency`/`Skew`는 추적 추정치이고, **`System time`(`[4]`)이 커널 시계에 아직 반영되지 않은 잔여 slew 오차(실제 보정 상태)** 다. `chrony` 공식 오차 상한은 `|System time| + Root dispersion + 0.5 * Root delay`이다.

## 5. 초기 Step vs 운용 중 Slew 구분
- **기동 전**: `makestep 0.1 3` (Central) / `makestep 0.1 2` (Edge)로 부팅 직후 큰 오차를 빠르게 제거한다. ROS 2 센서/게이트 노드 기동 전 `chronyc waitsync` 통과를 사전 조건으로 둔다.
- **운용 중**: `slew`만 허용하며 step이 발생하면 `SyncMonitor`가 양쪽 호스트의 `|Δwall - Δboottime| > 10 ms`를 감지해 `WALL_STEP_JUMP`로 즉시 fail-closed 래치한다.
