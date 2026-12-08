# 가상망 미들웨어 비교 v2 — Fast DDS · Fast DDS(튜닝) · Cyclone DDS · Zenoh (2026-11-26)

## 방법 (모든 RMW에 동일)
- 망: rootless netns 2개(Edge 10.77.0.1 ↔ veth ↔ Central 10.77.0.2), 같은 호스트. 실제 Wi-Fi·Tailscale·기본 RMW 무변경(환경 변수는 시험 프로세스에만).
- 입력: v1과 같은 합성 발행기 `sensor_pub.py` — /scan 10 Hz BestEffort KL5(244빔), /imu 100 Hz Reliable KL10, /odom 50 Hz Reliable KL50, /tf_static TransientLocal. 메시지 크기·QoS·발행 시간 동일.
- RMW: `fastrtps`(UDP 전용 프로파일, 기본 타이밍), `fastrtps_tuned`(UDP 전용 + writer heartbeatPeriod 100 ms — **시험 전용 프로파일** `scripts/distributed/transport/fastdds_udp_tuned_hb.xml`), `cyclonedds`(기본), `zenoh`(rmw_zenoh_cpp 0.1.11, netns마다 라우터 `rmw_zenohd`, Central 라우터→Edge 라우터 TCP 연결, SHM 꺼짐 기본값, 설정은 `ZENOH_CONFIG_OVERRIDE`로 프로세스에만).
- 조건 7개 × 4 RMW × **3회**(실행 순서 회전), 발행 15 s: normal, delay 20±5 ms, loss 2 %, delay 20 ms + loss 5 %, rate 500 kbit/s, 단절 2 s, 단절 8 s. 단절 조건은 복구 뒤 관측창이 짧아(약 2 s) **발행 30 s로 보충 실행**(`outage30s/`, 3회).
- 지표: 손실(보낸 개수 대비), Data Age(수신−stamp, 같은 커널 시계), 오래된 표본(Age>200 ms), 복구 시간(링크 복구→첫 신선 표본), 백로그(복구 뒤 도착한 오래된 표본 수), veth 대역폭, CPU/RSS(1 s 표본).
- 결과: `matrix/SUMMARY.md`(84회, 실패 0), `outage30s/SUMMARY.md`(24회, 실패 0), 실행별 원자료 `*/<rmw>__<cond>__r<n>/`(samples.csv, metrics.json, link_*.json, proc.csv, 로그).

## 주요 결과 (3회 평균±표준편차, /odom = Reliable 50 Hz)
| 조건 | Fast DDS | Fast DDS 튜닝 | Cyclone | Zenoh |
|---|---|---|---|---|
| normal: Age p99 | 2.2 ms | 2.2 | 2.3 | 3.2 (라우터 경유 +약 1 ms) |
| loss 2 %: /odom Age p99 / 오래된 표본 | **848±42 ms / 167** | 101±40 / 1.3 | **21.5±0.1 / 0** | 110±37 / 1.3 |
| loss 2 %: /scan(BestEffort) 손실 | 2.0 % | 2.4 % | 1.6 % | **0 %**(대신 Age p99 110 ms) |
| delay 20 + loss 5 %: /odom Age p99 | **934±50 ms** | 193±24 | 174±46 | 531±232 |
| rate 500 kbit/s(필요 대역 약 640 kbit/s): 손실 / Age p50 | 23.5 % / 3.6 s | 23.2 % / 3.8 s | 20.7 % / 3.6 s | 16.1 % / 3.3 s |
| 단절 2 s(30 s 발행): 복구 / 백로그 / Age max | 33±6 ms / 41 / 0.99 s | 26±2 / 41 / 0.99 s | 23±9 / 40 / 0.98 s | **1134±10 ms / 53 / 3.1 s** |
| 단절 8 s(30 s 발행): 복구 / Age max | 37±4 ms / 0.99 s | 33±4 / 0.99 s | 23±8 / 0.98 s | **4939±48 ms / 12.9 s** |
| 대역폭(normal) | 640 kbit/s | 649 | 629 | 663 |
| CPU(normal, 코어 1개=100 %) 발행/수신/라우터 | 4.7/8.3/– | 4.9/8.9/– | 4.6/9.6/– | 5.2/9.0/3.3(라우터 2개 합) |

## 해석 (측정에 근거한 것과 가설 구분)
- **Fast DDS 기본값의 손실 복구 지연(측정)**: Reliable 손실 표본이 다음 heartbeat까지 기다려 p99가 0.85–0.93 s. writer heartbeat 100 ms로 바꾸면 101/193 ms로 줄었다(대역폭 +1.5 %, 9.6 kbit/s). 원인은 Fast DDS 기본 heartbeatPeriod 3 s(문서값)로 보는 것이 수치와 맞는다 — 튜닝 효과로 간접 확인.
- **Cyclone**: 손실 조건에서 가장 낮은 Reliable 지연(2 %에서 p99 21.5 ms). 단절 복구도 가장 빠르다(23 ms).
- **Zenoh(rmw_zenoh, 라우터 간 TCP)**: 정상·지연 조건은 DDS와 비슷(+약 1 ms). 손실 시 **BestEffort /scan도 손실 0 % 대신 지연**(TCP 한 연결로 모두 보내 head-of-line blocking) — ROS QoS 의미가 DDS와 다르게 실현된다. **단절 복구가 1.1 s(2 s 단절) / 4.9 s(8 s 단절)로 느리고, 단절 중 쌓인 자료가 최대 12.9 s 늦게 도착**. 가설: TCP 재전송 타이머 지수 백오프(0.2→0.4→…→3.2 s 누적 시각과 복구 시점이 맞음). 검증·대책(라우터 lease·keep-alive·TCP user timeout 조정, UDP 링크)은 **미시험**.
- **DDS Reliable 백로그(측정)**: 단절 뒤 KL50 이력 약 40개가 Age 최대 약 1 s로 한꺼번에 도착. 수신 쪽(추정기·Gate)이 Age로 거르지 않으면 오래된 odom을 새것처럼 쓸 수 있다.
- **대역 제한**: 필요 대역보다 좁으면 모든 RMW가 큐 지연 수 초(netem 큐). RMW 선택보다 데이터량 축소(압축·주기·Plane 분리)가 우선.

## 측정 결함과 처리 (기록 보존)
- **라우터 누수**: `vnet2_run.sh`가 Central 라우터를 셸 함수로 백그라운드 실행해 `$!`가 서브셸을 가리켰다 → Zenoh 실행마다 Central `rmw_zenohd` 1개가 종료되지 않음(내 실행분 28개, 정리 완료). 영향: proc_sampler의 `zenohd` RSS 열이 누적돼 **RSS 값은 무효**(CPU는 유휴 프로세스라 영향 미미로 판단, 정량 미확인). 연결 대상(10.77.0.1)이 각자 사라진 netns에 있어 이후 실행 트래픽에는 섞이지 않았다고 판단. 스크립트 수정 후 확인 실행 `leakfix_check_zenoh/`에서 누수 0.
- 00:02에 시작된 `ros2 run rmw_zenoh_cpp rmw_zenohd`(별도 user/net namespace)는 이 시험 이전부터 있었고 소유를 확인하지 못해 그대로 두었다.
- 15 s 단절 실행의 복구 관측창 부족 → 30 s 보충으로 대체(15 s 결과도 보존).
- 분석 스크립트(Central SLAM 결과 분석, nice 19, 1코어)가 행렬 일부와 겹쳐 실행됨 — 24코어 중 1코어, 영향 미확인.

## 한계
같은 호스트 가상망(veth+netem): 실제 Wi-Fi 다중 경로·AP 전환·Tailscale DERP·LIMO CPU는 반영하지 않는다. Zenoh 결과는 rmw_zenoh 0.1.11 기본 설정 기준이며 튜닝 비교는 하지 않았다. 반복 3회.
