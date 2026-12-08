## T1 — IP ReasmFails 는 Depth 프레임 손실 건수가 아니다 (같은 실행에서 두 값을 나란히)

| 실행 | Depth 보낸 프레임 | Depth 손실 프레임 | 수신 쪽 IP 재조립 시도(조각 수) | 재조립 성공(ReasmOKs) | ReasmFails | UDP InErrors/RcvbufErrors | netem 드롭 패킷 | 해석 |
|---|---|---|---|---|---|---|---|---|
| E1__fastrtps__zstd3__none | 210 | 0 | 9529 | 225 | 0 | 0/0 | 0 | ReasmFails/손실 프레임 = — |
| E1__fastrtps__zstd3__loss0.5 | 210 | 32 | 9497 | 192 | 0 | 0/0 | 44 | ReasmFails/손실 프레임 = 0.0 |
| E1__fastrtps__zstd3__loss2 | 210 | 184 | 9332 | 33 | 6152 | 0/0 | 256 | ReasmFails/손실 프레임 = 33.4 |
| E1__fastrtps__rvl__none | 210 | 0 | 14129 | 450 | 0 | 0/0 | 0 | ReasmFails/손실 프레임 = — |
| E1__fastrtps__rvl__loss0.5 | 210 | 99 | 14063 | 290 | 3364 | 0/0 | 93 | ReasmFails/손실 프레임 = 34.0 |
| E1__fastrtps__rvl__loss2 | 210 | 199 | 13875 | 63 | 10269 | 0/0 | 339 | ReasmFails/손실 프레임 = 51.6 |
| E1__fastrtps__lz4__none | 210 | 0 | 16769 | 450 | 0 | 0/0 | 0 | ReasmFails/손실 프레임 = — |
| E1__fastrtps__lz4__loss0.5 | 210 | 102 | 16671 | 279 | 4588 | 0/0 | 112 | ReasmFails/손실 프레임 = 45.0 |
| E1__fastrtps__lz4__loss2 | 210 | 193 | 16459 | 68 | 12172 | 0/0 | 373 | ReasmFails/손실 프레임 = 63.1 |
| E1__fastrtps__raw__none | 210 | 2 | 79200 | 1800 | 0 | 5/5 | 0 | ReasmFails/손실 프레임 = 0.0 |
| E1__fastrtps__raw__loss0.5 | 210 | 209 | 78819 | 168 | 69602 | 0/0 | 393 | ReasmFails/손실 프레임 = 333.0 |
| E1__fastrtps__raw__loss2 | None | 0 | 77664 | 28 | 74611 | 0/0 | 1621 | ReasmFails/손실 프레임 = — |
| E3mtu1400__fastrtps__zstd3__none | 210 | 0 | 0 | 0 | 0 | 0/0 | 0 | ReasmFails/손실 프레임 = — |
| E3mtu1400__fastrtps__zstd3__loss0.5 | 210 | 46 | 0 | 0 | 0 | 0/0 | 66 | ReasmFails/손실 프레임 = 0.0 |
| E3mtu1400__fastrtps__zstd3__loss2 | 210 | 122 | 0 | 0 | 0 | 0/0 | 256 | ReasmFails/손실 프레임 = 0.0 |
| E3mtu1400rel__fastrtps__zstd3__loss2 | 210 | 0 | 0 | 0 | 0 | 0/0 | 248 | ReasmFails/손실 프레임 = — |
| E4ipfrag_hi256M_t3__fastrtps__zstd3__loss0.5 | 210 | 44 | 9475 | 179 | 46 | 0/0 | 67 | ReasmFails/손실 프레임 = 1.0 |
| E4ipfrag_hi256M_t3__fastrtps__zstd3__loss2 | 210 | 118 | 9367 | 103 | 127 | 0/0 | 241 | ReasmFails/손실 프레임 = 1.1 |
| E4ipfrag_hi256M_t3__fastrtps__rvl__loss0.5 | 210 | 46 | 14078 | 399 | 51 | 0/0 | 71 | ReasmFails/손실 프레임 = 1.1 |
| E4ipfrag_hi256M_t3__fastrtps__rvl__loss2 | 210 | 146 | 13866 | 250 | 201 | 0/0 | 303 | ReasmFails/손실 프레임 = 1.4 |
| E4ipfrag_hi256M_t3__fastrtps__raw__loss0.5 | 210 | 172 | 78820 | 1452 | 349 | 0/0 | 401 | ReasmFails/손실 프레임 = 2.0 |
| E4ipfrag_hi256M_t3__fastrtps__raw__loss2 | None | 0 | 77635 | 724 | 1077 | 0/0 | 1616 | ReasmFails/손실 프레임 = — |
| E4ipfrag_hi256M__fastrtps__raw__loss0.5 | 210 | 171 | 78788 | 1448 | 0 | 3/3 | 420 | ReasmFails/손실 프레임 = 0.0 |
| E4ipfrag_t3__fastrtps__raw__loss0.5 | 210 | 197 | 78805 | 592 | 43775 | 1/1 | 407 | ReasmFails/손실 프레임 = 222.2 |

주: ReasmFails 는 커널 IP 재조립 *실패 이벤트* 카운터(미완성 조각 대기열 만료·메모리 한도 퇴출 등)이며 프레임 수와 1:1 이 아니다(한 프레임이 여러 데이터그램·여러 조각 대기열이 될 수 있고, 한 프레임 손실이 여러 실패로 집계될 수 있다). 손실 *프레임* 수는 수신 순번(stamp) 기준 집계로만 센다.

## T2 — Zenoh 지연 원인 분리 (HOL blocking 을 확정하지 않고 요인별 증거 대조)

| 조건 | 구성 | n | 소형 토픽 odom Age p99/max | 제어 Age p99/max | Depth 손실 % / Age p99 | 비고 |
|---|---|---|---|---|---|---|
| loss2 | Zenoh 단일, Depth 포함(세트 A) | 3 | 191.3/291.2 | 72.8/174.8 | 1.4 / 191.5 | 같은 연결에 Depth 있음 |
| loss2 | Zenoh 단일, Depth 없음(세트 B) | 2 | 66.9/134.5 | 82.0/156.0 | — / — | 같은 연결에 Depth 없음 |
| loss2 | Cyclone 단일, Depth 포함(세트 A) | 3 | 82.0/141.2 | 68.1/101.4 | 61.9 / 4.0 | 같은 연결에 Depth 있음 |
| loss2 | Cyclone 단일, Depth 없음(세트 B) | 2 | 21.4/31.7 | 26.5/101.3 | — / — | 같은 연결에 Depth 없음 |
| loss2 | 혼합: Zenoh=센서·제어만 / Cyclone=Depth | 2 | 89.6/119.5 | 51.4/52.0 | 63.3 / 4.4 | TCP 재전송 세그먼트(Central 수신 ns 델타) 9, Edge 쪽 25 |
| loss2 | 혼합: Zenoh=Depth만 / Cyclone=센서·제어 | 2 | 33.6/137.4 | 51.2/100.9 | 0.7 / 115.7 | TCP 재전송 세그먼트(Central 수신 ns 델타) 0, Edge 쪽 220 |
| delay20_loss5 | Zenoh 단일, Depth 포함(세트 A) | 3 | 2453.5/2471.0 | 291.9/367.7 | 82.2 / 2458.6 | 같은 연결에 Depth 있음 |
| delay20_loss5 | Cyclone 단일, Depth 포함(세트 A) | 3 | 157.6/234.0 | 180.3/258.4 | 95.9 / 28.0 | 같은 연결에 Depth 있음 |
| delay20_loss5 | 혼합: Zenoh=센서·제어만 / Cyclone=Depth | 2 | 341.1/386.3 | 185.0/260.7 | 96.2 / 28.8 | TCP 재전송 세그먼트(Central 수신 ns 델타) 12, Edge 쪽 86 |
| delay20_loss5 | 혼합: Zenoh=Depth만 / Cyclone=센서·제어 | 2 | 187.6/255.5 | 188.5/240.7 | 81.9 / 3806.3 | TCP 재전송 세그먼트(Central 수신 ns 델타) 0, Edge 쪽 153 |

판독 기준: ① Depth 를 같은 Zenoh 연결에서 빼도(세트 B·혼합) 소형 토픽 Age 가 같이 길면 → *TCP 재전송 지연* 자체가 지배적(HOL 이 아니라 손실 복구). ② Depth 를 같이 실으면 소형 토픽 Age 가 더 길어지면 → 같은 연결·송신 큐 안에서 큰 프레임 *뒤에 줄 서는* 효과(큐잉·HOL) 기여. ③ 두 효과가 겹칠 수 있고 이 시험은 *송신 큐 길이·Zenoh 내부 우선순위 큐·애플리케이션(rclpy 단일 스레드) 큐*를 직접 계측하지 않았으므로 원인 확정은 미해결로 남긴다.

## T3 — 단일 RMW vs 혼합 RMW CPU 합계 (정상 링크, 평균)

| 구성 | n | Edge 프로세스 CPU % | Central CPU % | 라우터(zenohd) CPU % | 합계 % | 비고 |
|---|---|---|---|---|---|---|
| 단일 fastrtps | 3 | 33.8 | 45.6 | 0.0 | 79.4 | Python 시험 프로세스 포함(측정 도구 비중 큼) |
| 단일 fastrtps_tuned | 3 | 34.5 | 45.8 | 0.0 | 80.3 | Python 시험 프로세스 포함(측정 도구 비중 큼) |
| 단일 cyclonedds | 3 | 34.1 | 45.8 | 0.0 | 79.8 | Python 시험 프로세스 포함(측정 도구 비중 큼) |
| 단일 zenoh | 3 | 34.8 | 46.2 | 2.9 | 83.9 | Python 시험 프로세스 포함(측정 도구 비중 큼) |

(혼합 구성의 프로세스 CPU 는 proc_sampler 가 이름별 합산 → run 폴더 proc.csv 에서 직접 계산 — 아래 표)

| 구성 | n | Edge CPU % | Central CPU % | zenohd CPU % | 합계 % | RSS 최대 MB(edge/central/zenohd) |
|---|---|---|---|---|---|---|
| 혼합 ctl=cyclone/depth=zenoh | 2 | 66.2 | 75.8 | 0.4 | 142.4 | 499/282/30 |
| 혼합 ctl=zenoh/depth=cyclone | 2 | 69.0 | 79.3 | 2.4 | 150.7 | 501/291/30 |

## T4 — MTU 1280 시험(패킷 캡처 기준)

| 구성 | 링크 손실 | Depth 손실 % | 사용가능 % | IP 조각 패킷 수 / 전체 UDP·IP 패킷 | 단편화 데이터그램 수 | 조각수 p50 | 수신 IP ReasmFails | netem 드롭 |
|---|---|---|---|---|---|---|---|---|
| fastrtps_default | none | 0.0 | 100.0 | 11230 / 14386 | 227 | 50 | 0 | 0 |
| fastrtps_mtu1200 | none | 0.0 | 100.0 | 0 / 16104 | 0 | None | 0 | 0 |
| cyclone_default | none | 0.0 | 100.0 | 11496 / 14375 | 1129 | 11 | 0 | 0 |
| cyclone_frag1200 | none | 0.0 | 100.0 | 11717 / 14592 | 1129 | 12 | 0 | 0 |
| zenoh_default | none | 0.0 | 100.0 | 0 / 0 | 0 | None | 0 | 0 |
| fastrtps_default | loss2 | 94.29 | 5.71 | 11058 / 14225 | 239 | 49 | 8169 | 251 |
| fastrtps_mtu1200 | loss2 | 66.67 | 33.33 | 0 / 15911 | 0 | None | 0 | 291 |
| cyclone_default | loss2 | 63.33 | 36.67 | 11274 / 14197 | 1131 | 11 | 571 | 257 |
| cyclone_frag1200 | loss2 | 72.38 | 27.62 | 11479 / 14449 | 1129 | 12 | 1325 | 288 |
| zenoh_default | loss2 | 0.0 | 100.0 | 0 / 0 | 0 | None | 0 | 64 |
| cyclone_msg1250 | none | 0.0 | 100.0 | 8 / 15653 | 4 | 2 | 0 | 0 |
| cyclone_msg1250 | loss2 | 70.48 | 29.52 | 8 / 15437 | 4 | 2 | 0 | 307 |
