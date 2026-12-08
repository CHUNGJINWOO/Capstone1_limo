# vnet_baseline_20261126_Q4m7 — 가상망 센서 전송 기준선 (Fast DDS vs Cyclone DDS)

- 검증 수준: **virtual_network** (같은 노트북, 비특권 netns 2개 + veth + netem). 실제 호스트 간·학교 Wi-Fi·Tailscale 결과가 아님.
  두 netns가 같은 커널 시계를 쓰므로 지연은 정확한 편도 지연(전송+수신 처리). Fast DDS는 UDP 전용 프로파일(SHM이 /dev/shm 공유로 가상 링크를 우회하는 것 방지).
- 입력: 합성 센서(`scripts/distributed/vnet/sensor_pub.py`) — /scan 10 Hz BestEffort(KL5), /imu 100 Hz Reliable(KL10), /odom 50 Hz Reliable(KL50), /tf_static TransientLocal. 각 15 s.
- 원본 보존: 모든 조건·RMW에서 frame_id·covariance·빔 수 불일치 0, 순서 바뀜 0, /tf_static 수신·값 보존.
- 결과 전체: `results/SUMMARY.md`, 조합별 JSON.

## 핵심 관측
| 조건 | Fast DDS | Cyclone DDS |
|---|---|---|
| 정상 | 손실 0, 지연 p99 ≤ 2.5 ms | 손실 0, p99 ≤ 2.3 ms |
| 지연 20±5 ms | 손실 0, p99 ≈ 26 ms | 동일 |
| 손실 2% | /scan(BE) 5.3% 손실, /odom(Rel) 손실 0이지만 **p99 773 / max 872 ms** | /scan 0.7%, /odom p99 **21.6 ms** |
| 지연 20 ms + 손실 5% | /scan 10.7%, /odom p50 120 / **p99 880 ms** | /scan 3.3%, /odom p99 163 ms |
| 대역 500 kbit/s | 손실 0, **지연 p50 3.4 s / p99 6.7 s** (큐 적체) | p50 3.2 s / p99 6.3 s |
| 단절 2 s | 복구, /odom 재전송으로 오래된 샘플 p99 857 ms | 복구, /odom p99 845 ms |
| 단절 8 s | 복구, /odom p99 914 ms | 복구, 오래된 백로그 거의 없음(/odom max 2.7 ms) |

## 해석 (가설 포함)
- Reliable 센서(/odom, /imu)는 손실 환경에서 "유실 0"이지만 재전송 지연이 커져 **오래된 데이터가 늦게 도착**한다. Fast DDS 기본 설정에서 특히 크다(재전송 복구 주기 차이로 추정 — heartbeat 주기 등 설정 비교는 다음 단계). Gate의 센서 신선도 0.38 s를 넘는 지연이 생기므로, 손실 링크에서는 Reliable이 안전하다고 단정할 수 없다.
- 대역 부족 시 손실 없이 수 초 지연이 쌓인다(netem 큐) → tc 큐 상한·AQM(fq_codel)·P0~P5 우선순위와 센서별 송신량 제한이 필요하다는 근거.
- 같은 조건에서 Cyclone DDS가 손실 복구 지연이 더 짧았다. 단, 기본 설정끼리의 비교이며 Fast DDS 튜닝(heartbeat, flow control) 후 재비교 필요. Zenoh는 netns별 router 구성이 필요해 아직 미측정.
- 반복 1회(조건당 15 s) — 분산·이상치 판단에는 반복이 더 필요.
