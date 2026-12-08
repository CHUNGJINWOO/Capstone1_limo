# S2 — Depth 무손실 압축 ROS 2 노드 (2026-11-25, `capstone_ws/src/limo_depth_codec`)

| 항목 | 결과 | 검증 수준 |
|---|---|---|
| 구성 | `rvl.c`(실험 폴더 검증본, 해시 동일 `d18ccde8…`) + C++ LDC1 컨테이너 + `depth_codec` 노드(mode compress/decompress) | 구현 |
| 빌드 | C11/C++17 `-Wall -Wextra -Wpedantic -Werror` | static |
| 컨테이너 gtest 6/6 (ASan+UBSan 동일) | 16UC1·mono16·32FC1, padding·big-endian, NaN payload 비트, 손상 1,600회 중 잘못된 픽셀 반환 0, 상한 위반 거부 | unit |
| Python↔C++ 상호 운용 12/12 | 양방향 비트 일치, C++ 미지원 코덱(lz4) 명시 거부 | unit |
| 격리 ROS 2 10/10 (2회) | 640×400 16UC1 15 Hz 45/45 비트 일치·stamp·frame_id·CameraInfo 보존, 32FC1(320×200) NaN/Inf 보존, 손상·과대 헤더 거부 후 노드 생존, 처리 지연 40 ms 모의에서 200장 중 64–67장 슬롯 버림·최신 프레임 전달·RSS 증가 < 1 MB, 입력 단절 시 `input_stale` | isolated_ros2 |
| 지표(합성 데이터, 노트북 x86) | 압축률 p50 2.32, 압축 p50/p95/max 5.0/5.5/9.4 ms, 복원 3.4/5.0/5.8 ms, RSS 약 27 MB/노드 | isolated_ros2 — Jetson·실 카메라 아님 |
| **발견: 큰 메시지 전달** | 복원된 1.0 MB(640×400 32FC1)·1.2 MB 16UC1 `Image`가 기본 Fast DDS BestEffort로 rclpy 구독자에게 **도착하지 않음**(복원 노드 out 카운터는 증가 — 코덱 문제 아님). 0.25–0.5 MB는 정상. 원인 후보: Fast DDS 기본 SHM 세그먼트(512 KB) 초과 후 UDP 조각 손실, 수신 소켓 버퍼. **미확정** | isolated_ros2 관측 |
| 미검증 | 실 Astra 압축률(최종 코덱 미확정 — RVL은 후보), Jetson CPU, 가상망 대역 제한, 큰 메시지 전송 설정(SHM 세그먼트·소켓 버퍼·intra-process 구성) | BLOCKED/다음 |
설계 선택: 단일 슬롯 우편함(최신 프레임만), header 그대로 복사(수신 시각으로 덮어쓰지 않음), 다른 호스트 stamp를 지금 시각과 비교하지 않고 로컬 큐 체류 시간만 상한(`max_queue_age_ms`), 손상 프레임은 부분 복원 없이 폐기·집계.

## 2026-11-25 추가: 큰 메시지 원인·해결
- 원인 진단과 행렬 결과: `scripts/distributed/transport/README.md`. 기본 SHM 512 KiB 초과 샘플이 UDP 조각으로 가고 BestEffort가 조각 손실 시 샘플 전체를 버림(C++ 구독자도 손실 → Python 전용 아님).
- 해결(같은 호스트 Central 프로세스 한정): `fastdds_shm_large.xml`(SHM 16 MiB). S2 격리 시험에서 1 MB 복원 영상 전달 False → True, 나머지 10/10 유지.
- 다음: Depth 복원 → PointCloud → 장애물 필터를 composable node + intra-process로 묶어 직렬화·복사 제거(미구현).
