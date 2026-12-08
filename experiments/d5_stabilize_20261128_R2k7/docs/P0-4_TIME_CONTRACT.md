# P0-4 시간 계약 (2026-11-28, 코드 분석 + 가상망 모의 오차. 두 실제 호스트 미검증)

## 어떤 시계가 어디에 쓰이는가
| 판정 | 시계 | 호스트 간 동기에 의존? |
|---|---|---|
| Edge Gate 명령 유효(토큰 나이 200 ms, TTL, 필수 입력 380 ms, 승인 유효기간) | **LIMO 단조 시계** (`RCL_STEADY_TIME`) | 아니오. `issued_at`은 진단용 |
| CommandBinder·IPC·목표 게이트 keepalive·Fleet 어댑터 무응답 | 노트북 단조 시계 | 아니오 |
| D3 Fence: `PRE_EPOCH`(stamp < since_ns), `STALE`(now−stamp > 500 ms), `FUTURE`(stamp−now > 20 ms) | **LIMO가 찍은 source stamp** vs **노트북 ROS 시각** | **예** |
| 게이트 위치추정 나이(−1.5~1.0 s), Nav2 TF `transform_tolerance` | stamp vs 노트북 ROS 시각 | 예 |
| Gazebo(`use_sim_time`) | 양쪽이 같은 `/clock` | 해당 없음 — **시뮬레이션으로는 시계 오차를 시험할 수 없다** |

## 왜 LIMO가 20 ms 이상 빠르면 센서가 거부되는가
`stamp − now = 오프셋 − 전달 지연`. 전달 지연이 몇 ms인 odom·TF부터 `FUTURE`가 된다(오프셋 > 20 ms + 지연).
stamp는 고치지 않는다(다른 TF·CameraInfo 대응이 깨진다).

## `--clock-offset-ns`가 신선도에 반영되는가
**반영되지 않았다.** 이 값은 central_net의 `since_ns`(세대 시작 시각)와 `connected` 판단에만 쓰였고, D3 Fence는 보정 없이 비교한다. 따라서
`+50 ms`를 알려 주면 세션은 열리고 센서는 전부 `FUTURE`로 버려져 원인이 드러나지 않았다.

## 변경 (허용 범위는 늘리지 않음)
- 오프셋은 `Edge − Central`(+면 LIMO가 앞섬), **불확실도**(`--clock-uncertainty-ns`)를 함께 요구한다.
- `|오프셋| + 불확실도 ≤ 20 ms`일 때만 센서 세션을 연다. 아니면 `connected=false`, `clock_problem=CLOCK_OFFSET_UNKNOWN|EXCEEDS_LIMIT`.
- `--assume-synced`(같은 호스트 시험), `--sim-clock`(Gazebo)은 이전과 같다. 단위 시험 `ClockGuardTest`.

## 가상망 결과 (Mock Edge의 stamp를 어긋나게 함)
| run | Edge stamp 오차 | 선언 | 결과 |
|---|---|---|---|
| s21 | +50 ms | 동기 가정 | odom·TF·scan·depth `FUTURE`, 그래프 미준비, 이동 0 (기존 동작) |
| s22 | +50 ms | 오프셋 50 ± 2 ms | 세션 단계에서 `CLOCK_OFFSET_EXCEEDS_LIMIT`, 이동 0 |
| s23 | +10 ms | 오프셋 10 ± 2 ms | 준비됨(센서 나이 약 10 ms) |
| s24 | **−300 ms** | 동기 가정(틀린 가정) | **준비됨**. 모든 센서 나이가 약 310 ms로 보이고 500 ms 한도의 60%를 소모한다 |

## 남은 것
- 선언한 오프셋이 틀리면(s24처럼 느린 방향) 코드로는 알 수 없다. 선언은 **측정값**이어야 한다. 실행 중 최소 전달 나이를 상태에 내보내
  선언값과 대조하는 점검은 제안만 한다.
- 두 호스트의 실제 오프셋·불확실도·시간에 따른 변동(chrony)은 **측정하지 않았다**. 월요일 차단 항목이다. `--assume-synced`를 두 호스트
  구성에 쓰지 않는다.
- LiDAR·Depth 드라이버가 stamp에 어떤 시각(측정 시작/발행)을 넣는지 실차에서 확인하지 않았다.
