# P1 대역 · CPU · SHM (2026-11-28, 노트북 1대의 격리 가상망. 실제 Tailscale·LIMO 미측정)

Mock Edge(H107 실측 Depth 프레임 반복, 압축은 실제 C++ 코덱), 링크는 veth + `netem`. "나이"는 stamp부터 노트북 로컬 발행까지.

## 대역 (s20·s35~s38, 기능 시나리오 34개 항목)
| 링크 | 원격 Depth | 선로 실측(Edge→Central) | Depth 페이로드 | scan/odom 나이 p99 | Depth p99 | 결과 |
|---|---|---|---|---|---|---|
| 제한 없음 | 15 Hz | 6.04 Mbit/s | 5.05 | 7 / 8 ms | 15 ms | 34/34 |
| 제한 없음 | 7.5 Hz | 3.36 Mbit/s | 2.61 | 7 / 9 ms | 15 ms | 34/34 |
| 10 Mbit/s | 15 Hz | **9.82(포화)** | 5.00 | **300 / 319 ms** | 343 ms | **24 PASS / 10 FAIL** |
| 10 Mbit/s | 7.5 Hz | 6.44 | 2.60 | 57 / 54 ms | 56 ms | 34/34 |
| 10 Mbit/s | 5 Hz | 4.67 | 1.76 | 72 / 53 ms | 99 ms | 34/34 |

- 15 Hz의 실패는 **성능 저하가 안전 차단으로 이어진 것**이다: 센서·토큰이 늦어져 Edge Gate가 `TIMEOUT_STOPPED`로 정지했다. 늦은 명령이
  수락된 것은 아니다.
- 속도 제한 링크에서는 선로량이 제한 없는 링크의 약 1.9배(7.5 Hz: 6.44 대 3.36)였다. Reliable QoS의 재전송으로 **추정**한다(패킷 내용은
  분석하지 않았다). 페이로드만으로 필요한 대역을 계산하면 부족하다.
- 제어 신선도 우선 설정: 10 Mbit/s급이면 `D5_LINK_HZ=7.5` 이하. 이 제한은 **링크로 보내는 Depth**에만 적용된다. LIMO 안의 안전 센서
  경로(Safety Gate의 LiDAR·odom)는 링크 설정과 무관하게 원래 주기다.
- 큰 적응형 전송 계층은 만들지 않았다.

## CPU (24 스레드 PC, `taskset`으로 Edge=16~19(E 코어 4개), Central=0~15)
| run | 부하 | 결과 | 관찰 |
|---|---|---|---|
| s32 | 없음(분리만) | 34/34 | Edge를 E 코어 4개에 묶은 것만으로 Mock scan 10→6.1 Hz, odom 35→26.7 Hz |
| s33 | Central 코어에 계산 루프 32 | 34/34 | 나이 p99 ≤ 23 ms(최대 116 ms). 차단 없음 |
| s34 | Edge 코어에 계산 루프 8 | **준비 실패(차단 유지)** | Mock 센서 발행이 2.4 Hz로 굶음 → `DEPTH_MISSING_OR_STALE` → 목표 불가. 안전 방향 |

- 이전 CPU 부하 실패(v33: 22개 중 13 PASS, 9 FAIL)도 로그의 `LOCAL_INPUT_STALE`로 보아 같은 원인이다: **Edge 쪽(Mock 센서) 프로세스가 CPU를
  얻지 못해** Edge Gate의 필수 입력 380 ms를 넘긴 정상 차단이다. Central 부하만으로는 재현되지 않았다.
- Mock(Python)은 실제 드라이버가 아니다. LIMO의 CPU 여유·열, 코덱+Edge Gate 부담은 **실차에서 측정해야 한다**(미검증).

## SHM
Depth를 쓰는 가상망 구성의 Central 사설 `/dev/shm`: 4 GB 중 **1.08 GB(26%)** 사용(s20·s32·s33, 종료 시점 1회 측정). 이전 1 GB 한도에서
Nav2 SHM 초기화가 실패한 것(D5 v02)과 일치한다. 한도 4 GB 유지. Gazebo 구성은 Depth가 없어 D3의 loopback 프로파일을 쓰며 사설 SHM이 없다.
장시간 실행의 증가 여부는 측정하지 않았다.
