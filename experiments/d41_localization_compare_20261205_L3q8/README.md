# d41 — 위치 추정 대안 비교 (2026-12-05, L3q8)

LIMO 접속·배포·구동 없음. 전부 **실차 기록의 노트북 격리 재생**(`unshare` + `/tmp/d5_vnet.lock`)이다. 기존 EKF(`/odometry/filtered`)는 그대로 두고 map→odom 추정기만 바꿨다.

## 1. 결론

- **현장은 AMCL 유지.** 이 한 개의 기록에서는 SLAM Toolbox Localization 이 AMCL(배포 매개변수)보다 보정이 크게 튀고, 틀린 초기 위치에서 덜 회복했다. 채택 근거가 없다.
- 이것은 "SLAM Toolbox 가 일반적으로 나쁘다"는 결론이 아니다. 기록 1개, 참값 없음, SLAM Toolbox 는 설치 예시 값에 가까운 설정 한 벌만 시험했고 조정하지 않았다.
- Cartographer 는 "동작함 + 자원 사용량"까지만 확인했다(아래 §4.3). 능력 비교가 아니다.

## 2. 입력

| 항목 | 내용 |
|---|---|
| 기록 | 12-04 2F 실차 맵핑 `mapvideo_1204s` 369 s. 재생용으로 map→odom TF 를 뺀 사본 `local_data/d41_loc_1205/input_1204s` |
| self 지도 | 12-03 `…2f_final_1632` 저장본. 재생 기록의 시작점과 좌표계가 같다(초기 위치 0,0,0) |
| cross 지도 | 12-03 `…2f_hold_1618` 저장본(앞선 다른 세션). 기록과 **부분적으로만** 일치. 초기 위치 (3.448, −10.999, 2.697)는 전역 정합으로 구했고(정합률 .90, 광선 .61) 엄격 기준에는 못 미친다 |
| 초기 위치 | p0 = 기준, p1 = +0.5 m·+20°, p2 = +2.1,+2.1 m·+90° |
| 추정기 | amcl: 배포 Agent 의 `AMCL_KEYS` + map_server, 60 s 동안 1 Hz nomotion 갱신. slamloc: `localization_slam_toolbox_node`, d28 `slam_light.yaml` + localization 모드(`scan_buffer_size 3`), 저장 pose graph. carto: 같은 기록으로 만든 pbstream + pure localization |

## 3. 지표의 뜻과 한계

- **정합률(fit)**: 추정 자세에 놓은 스캔 끝점이 지도 점유 칸(3×3 팽창)에 닿는 비율. Agent 확정 판정과 같은 정의. **느슨하다** — self 지도 p0 에서는 보정 없는 odom 연장(대조군)도 표본의 98 % 가 .6 이상이다.
- **광선 일치율(ray)**: 지도에서 쏜 기대 거리와 측정 거리가 0.25 m 안에 드는 빔 비율. 약 0.27 m 어긋남에도 크게 떨어진다(self AMCL 의 낮은 ray 값이 이 경우. 같은 지도에서 기록 당시 SLAM 자세는 t=60/120/300 s 에 ray .38/.82/.78). self 지도는 그 SLAM 이 만든 것이라 SLAM 자세에 유리하다.
- **참값이 없다.** 아래의 "차이"는 정확도가 아니라 두 추정의 서로 차이다.
- 회복 시각: 같은 지도·추정기의 p0 실행과 0.3 m·10° 안에 5 s 이상 머문 첫 시각.
- 위치 상실: 정합률 .4 미만이 3 s 이상 이어진 구간 수.
- CPU 는 노트북(1코어 대비 %), 6개 변형을 동시에 실행(carto 는 단독). LIMO Jetson 부하가 아니다.

## 4. 결과

원자료: `runs/{main_r1,main_r2,carto_r1}/metrics.json`, 비공개 `local_data/d41_loc_1205/<run>/<변형>/result.npz`. `runs/smoke1` 은 도구 확인용 짧은 실행.

### 4.1 self 지도 (main_r1)

| 변형 | fit 중앙값 (대조군) | fit≥.6 | fit<.4 | 상실 | 20 cm/10° 넘는 보정 (최대) | 틀린 초기값에서 회복 |
|---|---|---|---|---|---|---|
| amcl p0 | .815 (.781) | .997 | 0 | 0 | 0 (.05 m/2°) | – |
| amcl p1 | .789 (.221) | .980 | 0 | 0 | 0 (.05 m/2.6°) | 21 s |
| amcl p2 | .755 (.031) | .551 | .425 | 4 | 8 (.75 m/163°) | 176 s |
| slamloc p0 | .683 (.782) | .921 | .024 | 1 | 6 (1.4 m/10.6°) | – |
| slamloc p1 | .667 (.219) | .665 | .055 | 2 | 7 (1.89 m/7.5°) | 134 s |
| slamloc p2 | .149 (.031) | 0 | 1.0 | 1 | 3 (.28 m/4.8°) | 못 함 (끝 6.1 m/67°) |

- 기록 당시 SLAM 자세와의 차이 중앙값/95 %/끝: amcl p0 .27/.49/.27 m, slamloc p0 .90/1.57/1.57 m.
- amcl p0 ↔ slamloc p0 차이 .62/1.44/1.44 m (중앙값/95 %/최대).

### 4.2 cross 지도 (main_r2)

| 변형 | fit 중앙값 (대조군) | fit≥.6 | fit<.4 | 상실 | 큰 보정 (최대) | 회복 |
|---|---|---|---|---|---|---|
| amcl p0 | .688 (.411) | .806 | .003 | 0 | 0 (.05 m/2.3°) | – |
| amcl p1 | .705 (.103) | .782 | .021 | 1 | 0 (.07 m/3.3°) | 94 s |
| amcl p2 | .708 (.049) | .542 | .247 | 2 | 6 (.42 m/14°) | 128 s |
| slamloc p0 | .193 (.404) | .229 | .640 | 5 | 3 (1.58 m/9.2°) | – |
| slamloc p1 | .152 (.103) | .160 | .712 | 4 | 2 (.28 m/4.6°) | 못 함 (끝 1.87 m/9°) |
| slamloc p2 | .037 (.049) | 0 | 1.0 | 1 | 3 (.28 m/4.6°) | 못 함 (끝 2.16 m/112°) |

slamloc p0 은 보정 없는 대조군보다 정합률이 낮았다. 회복 열의 slamloc p1·p2 끝 차이는 **나빠진 slamloc p0 대비**라 의미가 더 약하다.

### 4.3 Cartographer (carto_r1, 같은 기록으로 만들고 같은 기록에서 찾음)

fit .971, fit≥.6 .982, 상실 0, 큰 보정 0. CPU 15.1 %, RSS 71 MB (pure localization 노드만). 자기 자료라 높은 값이 당연할 수 있다. 시작 자세가 지도 원점이라 초기 위치 시험도 아니다. 실차 저장 지도에는 pbstream 이 없다.

### 4.4 초기 위치 확정 시간

| | p0 | p1 | p2 |
|---|---|---|---|
| fit≥.6 이 이어진 첫 시각, self amcl / slamloc | 2.8 / 2.4 s | 9.5 / 72.9 s | 160.9 s / 없음 |
| 같은 값, cross amcl / slamloc | 3.2 / 2.4 s* | 11.6 / 2.4 s* | 142.7 s / 없음 |

\* cross slamloc 의 2.4 s 는 처음 잠깐 맞은 것이고 이후 상실됐다. 이 정의 하나만으로 "확정"이라 하면 안 된다.

**AMCL 공분산은 틀린 위치에서도 곧바로 통과한다**(p2: 0.9 s 에 첫 통과, self 에서 전체의 50 %, cross 82 %). slam_toolbox `/pose` 공분산은 6 m 틀려도 작다(.0032). 두 추정기 모두 공분산만으로 위치를 믿을 수 없다. 현행 Agent 의 정합률 확인·전역 재검증은 유지해야 한다.

### 4.5 자원 (노트북)

| 추정기 | CPU (1코어 %) | 최대 RSS |
|---|---|---|
| AMCL + map_server | 2.2–2.4 + 1.2–1.3 | 33–35 + 33–34 MB |
| slam_toolbox localization | 3.5–4.6 | 51–53 MB |
| Cartographer pure localization | 15.1 | 71 MB |

## 5. 호환성·연동 조사

- **Pose graph**: 웹 SAVE 로 만든 현장 지도에는 `graph.posegraph`+`graph.data` 가 있고 slam_toolbox 2.6.10 localization 이 읽었다. 별도 변환 불필요.
- **TF 중복**: 재생 그래프에서 `/tf` 발행자는 추정기 1개 + rosbag2_player 뿐(입력에서 map→odom 제거). AMCL/slamloc 은 `/map` 발행자 1개. carto 실행은 occupancy grid 노드를 띄우지 않아 `/map` 발행자 0.
- **AMCL 에 묶인 부분**(`localization_worker`): map_server+amcl 소유, `/amcl_pose` 공분산(.25/.30), `/request_nomotion_update`, `/map` 지문 대조, 기동 전 `/map` 발행자·slam_toolbox 존재 시 거부, planner `allow_unknown=false`.
- **교체하려면**: slam_toolbox 가 내는 `/map` 은 저장 지도와 지문이 다르므로 map_server 가 `/map` 을 맡고 slam_toolbox 출력은 다른 이름으로; `/amcl_pose` 대신 `/pose`, 공분산 판정은 쓰지 말고 정합률+광선+전역 재검증; map→odom 발행자 1개 검사; nomotion 갱신 대체 수단; `/initialpose` 재설정 동작 확인(**미시험**). 확정 실패 시 모터 차단은 지금 구조 그대로 둔다(이번에 바꾼 것 없음).
- **기존 ICP/PLICP**(`d28/localization/icp`): 스캔 간 odometry 다. 지도 기반 위치 추정기가 아니라 대체 후보가 아니다. EKF 입력 보강 후보일 뿐(미시험).
- **RTAB-Map localization**: 카메라 포함 기록과 그 DB 가 필요하다. `1204s` 에는 카메라가 없어 같은 조건 비교 불가(미시험).
- **마커(AprilTag/ArUco)**: d36 은 합성·루프백까지만. apriltag-ros 설치 미승인. 초기 위치 보조 후보로 남긴다(미시험).

## 6. 남은 한계와 다음에 필요한 것

- 참값 없음. 현장에서 바닥 표시 지점 몇 곳의 위치를 실측해 비교해야 정확도를 말할 수 있다.
- 기록 1개·2F·로봇이 맵핑 중 움직인 궤적. NAV 상황(`/amcl_pose` 포함) 기록이 없다. 촬영 때 `BAG_LIST=topics_navloc.txt`(`field/topics_navloc.txt`)를 쓰면 확보된다(`session.sh install` 다시 필요, 접속 승인 사항).
- slam_toolbox localization 매개변수(탐색 범위, buffer, 응답 임계) 조정, 다른 층·긴 복도, Jetson 부하는 미시험.

## 7. 재현

```bash
experiments/d41_localization_compare_20261205_L3q8/tools/replay.sh local_data/d41_loc_1205/input_1204s <새 실행> $(cat local_data/d41_loc_1205/variants.txt)
```

```bash
experiments/d41_localization_compare_20261205_L3q8/tools/replay_carto.sh local_data/d41_loc_1205/input_1204s <새 실행>
```

지표: ROS setup 셸에서 `tools/metrics.py runs/<실행> local_data/field_video/mapvideo_1204s/limo_bag/mapvideo_1204s_bag_162420/bag` (원본 bag: self 지도의 SLAM 자세 비교에 필요).

참고(대부분 커뮤니티 자료): [slam_toolbox localization 모드 문답](https://answers.ros.org/question/395174/how-to-properly-use-the-localization-mode-of-slam_toolbox/), [정지 중 위치 어긋남 문답](https://answers.ros.org/question/369118/slam_toolbox-localization-offset-when-robot-is-not-moving), [slam_toolbox 패키지](https://index.ros.org/p/slam_toolbox/), [Cartographer pure localization 설정 문답](https://answers.ros.org/question/347334/settings-for-pure-localization-for-cartographer_ros), [cartographer_ros demos](https://google-cartographer-ros.readthedocs.io/en/latest/demos.html). Humble 에서의 재위치 추정 한계를 정한 공식 문서는 찾지 못했다.

## 8. 추가 (2026-12-05): ICP 계열 비교와 해석 범위
`icp/README.md`. AMCL 이 앞섰다는 위 결과는 **기록 1개(12-04 `1204s`)와 현재 설정**에 한정한다. SLAM Toolbox Localization 의 매개변수 조정·초기 위치 재설정과 Cartographer Pure Localization 비교는 후속 연구다. AMCL 공분산이 틀린 위치에서도 통과한 결과는 보존하며, 기존의 독립 지도 정합률·위치 확정 검사를 유지한다.
