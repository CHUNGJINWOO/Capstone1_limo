# Fast DDS 대용량 메시지 진단 (2026-11-25, 같은 호스트, 격리 netns loopback)

## 문제
S2 복원 노드가 낸 1 MB 이상 `sensor_msgs/Image`가 기본 설정 BestEffort 구독자에게 도착하지 않음(복원 노드 out 카운터는 증가).

## 행렬 결과 (`run_large_msg_matrix.sh`, 10 Hz × 20개, 수신/20)
| 크기 | QoS | default(SHM 512 KiB + UDP) py / C++ | udp_only py / C++ | shm_large(16 MiB) py / C++ |
|---|---|---|---|---|
| 0.5 MB | BestEffort | 20 / 20 | 20 / 20 | 20 / 20 |
| 1 MB | BestEffort | **14 / 19** | 18 / 19 | **20 / 20** |
| 2 MB | BestEffort | **13 / 15** | 18 / 14 | **20 / 20** |
| 0.5–2 MB | Reliable | 20 / 20 | 20 / 20 | 20 / 20 |

## 해석
- C++ 구독자도 잃으므로 Python 전용 문제가 아니다(Python은 수신 처리 속도 차이로 더 많이 잃는 경향).
- 기본 SHM 세그먼트(512 KiB)보다 큰 샘플은 UDP 조각(fragment)으로 가고, BestEffort는 조각 하나만 잃어도 샘플 전체를 버린다 → 손실.
  Reliable은 조각 재전송으로 모두 도착. SHM 세그먼트를 키우면 같은 호스트에서는 조각 없이 전달.
- 앞서 S2 시험에서 "0/5 도착"이었던 것은 KeepLast(1)+연속 버스트 조건에서 손실이 더 컸던 것(같은 원인으로 판단, 확정 실험은 위 행렬).

## 조치 (적용 범위: 신규 분산 프로파일의 Central 같은 호스트 프로세스만)
1. 같은 호스트 대용량(Depth 복원 영상 등): `fastdds_shm_large.xml`(SHM 16 MiB + UDP 폴백)을 프로세스 환경 변수 `FASTRTPS_DEFAULT_PROFILES_FILE`로 지정. S2 격리 시험에서 1 MB 복원 영상 전달 False→True 확인. 전역 설정·기존 실차 실행은 바꾸지 않는다.
2. Depth 복원 → PointCloud → 장애물 필터는 **ROS 2 composable node + intra-process**(같은 프로세스, `unique_ptr` 전달로 직렬화·복사 생략)로 묶는 것을 다음 단계로 검토(미구현).
3. 호스트 간(Edge→Central)은 압축 Depth(≈0.2 MB, 합성 기준)라도 Tailscale MTU 1280에서는 IP 조각이 생긴다 → 가상망(A2) 시험에서 BestEffort 손실률 측정 후 QoS 결정(미검증).
