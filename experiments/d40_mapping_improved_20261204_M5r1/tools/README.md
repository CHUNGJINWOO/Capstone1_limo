# d40 분석 도구 (2026-12-04, 노트북 전용, 로봇 접속 없음)

결과와 원본 수치는 Git 제외 폴더(`local_data/`)에 둔다(실내 공간 정보 포함). 보고서·발표에 쓸 때도 이 원본을 보존한다.
PlotJuggler 3.17.2·evo 1.38.0 은 `local_data/pkg_1204/` 에서 실행한다(시스템 패키지 변경 없음.
evo 1.38.3 은 Python 3.11 이상이 필요해 3.10 에서 쓸 수 있는 가장 새 1.38.0).

## 1. 공통 시간축 CSV

```bash
python3 -s tools/timeline.py <rosbag2 폴더> <새 출력 폴더> [--monitor monitor.jsonl]
```
(ROS 환경 source 뒤) → `timeline.csv`(10 Hz: 명령 사슬, 바퀴, IMU, EKF, SLAM 보정, AMCL, 센서 지난 시간, LIMO 상태), `timeline.png`, `summary.json`.
기록에 없는 주제는 `summary.json` 의 `missing` 에 남고 열은 빈 칸이다.

## 2. PlotJuggler

```bash
tools/plotjuggler/open.sh <timeline 결과 폴더>     # 창에서 열 목록의 t 를 고르고 OK → 4개 탭
tools/plotjuggler/open.sh <rosbag2 폴더>           # 주제 선택 창에서 Ctrl+A, OK → 3개 탭
```
* 레이아웃 원본: `timeline.xml`, `bag.xml` (`make_layouts.py` 로 만든다).
* "Can't find one or more curves" 창은 그 기록에 없는 주제 목록이다(12-04 기록에는 `/cmd_vel_cm`, `/cmd_vel_checked` 가 없다). OK 를 누른다.
* 확인 수준: 12-04 실차 기록으로 두 경로 모두 화면 캡처 확인(`local_data/d40_pj_1204/shot5`, `bag_shot4`). `check_headless.sh` 는 격리 이름공간의 VNC 화면을 찍는다.

## 3. evo 궤적 비교

```bash
tools/evo/compare.sh <rosbag2 폴더> local_data/d40_evo_1204/<새 이름>
```
바퀴 odom(`/odom`)·EKF(`/odometry/filtered`)·SLAM(map→odom ∘ EKF)의 TUM 파일, 그래프, `summary.md`.
**참값이 없다. '차이'는 정확도가 아니다.** SLAM 궤적은 EKF 에 보정을 얹은 값이라 EKF 와 독립이 아니다.

### 결과 (실차 기록의 오프라인 분석)

| 기록 | 시간 | 바퀴 길이 | EKF 길이 | SLAM 길이 | SLAM 대비 EKF 차이 평균/최대 | EKF 대비 바퀴 방향 차이 평균/최대 |
|---|---|---|---|---|---|---|
| 12-04 H107 `h107_1623` | 370 s | 12.66 m | 12.65 m | 16.48 m | 0.40 / 0.66 m | 9.1 / 34° |
| 12-03 MC 1층 `mc_f1_v2` | 1171 s | 51.9 m | 51.9 m | 70.6 m | 3.2 / 11.7 m | 7.1 / 32° |
| 12-03 MC 2층 `mc_f2` | 2746 s | 112.7 m | 406.9 m | 696.8 m | 10.2 / 145.9 m | 52 / 140° |

* SLAM 길이가 더 긴 것에는 보정이 튀는 구간이 길이에 더해진 몫이 있다. 이동 거리의 증가가 아니다.
* `mc_f2` 의 EKF 는 시작 1782 s 부근 바퀴 odom 이 160 s 끊긴 동안 홀로 약 300 m 를 흘렀다(기존 EKF 설정).
  `d28/uart_recovery_1203` 의 재생 분석(160 s 공백에 165.7 m, noaccel 3.28 m)과 같은 현상이다. 이 비교는 noaccel 을 다시 재생하지 않았다.
