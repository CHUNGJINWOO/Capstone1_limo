# limo_base 상태 시각·종료 격리 조사 (2026-11-26)

## 확인 및 의미
실차 q13 `robot_ws/src/limo_base/src/limo_driver.cpp` SHA-256 `1dd98fca8500a65f5ff7e3ef342c0331ced620a817dda923f752d49d060ec979`은 노트북 복사본과 일치한다. node·serial 및 관련 header 5개 소스 해시도 일치. mc_trial_ws에는 limo_base 패키지가 없어 q13 설치 실행 파일이 선택된 상황이다. 실차 바이너리 SHA-256 `e6311b5b892367c114e13813e0df73b8fb03f5cc6c25e28ddbf43f6dd18247e1`, Build ID `ee1e7859c8e92cdfe65804ec6d6a619acaf793ba`; 바이너리 빌드 당시 소스의 독립 해시가 없어 완전 동일성은 미확정. 보존 legacy 버전도 같은 시각 할당·빈 소멸자 패턴이다.

`processRxData`에서 시리얼 프레임 첫 헤더 바이트를 인식할 때 `get_clock()->now().seconds()`로 ROS Clock 초값을 저장한다. STM32 측정 시각이 아니라 **호스트 수신 프레임 시작에 근사한 시각**이다. ROS Clock은 `use_sim_time`이 false면 system time을 따르며 true면 /clock을 따른다. steady clock은 경과시간/수신 간격용으로 분리해야 하고 ROS header와 무조건 빼면 안 된다. 실제 중단 시험 Graph 목록에 `/clock`은 없었고 launch에서 base의 use_sim_time 설정을 찾지 못했다. 종료된 실제 node의 파라미터를 조회하지 못해 실제 use_sim_time=false는 확정하지 않는다. LIMO의 system clock은 조사 당시 NTP synchronized였다.

`publishLimoState(double stamp)`에서 `rclcpp::Time(stamp)`는 double 초값을 정수 nanoseconds 생성자로 넘겨 약 1.795초가 된다. IMU는 `RCL_S_TO_NS(stamp)`로 변환하고 같은 수신 시작 시각을 쓴다. wheel odom header는 `get_clock()->now()` 발행 시점이며 수신 시각과 다르고, odom 적분 dt는 프레임 수신 시각이다. 코드에서 STM32 자체 시각을 확인하지 못했다. 초 단위 double의 정밀도 손실도 남는다. 오래된 값을 현재 발행 시각으로 덮지 않는다.

## 종료 증거와 격리 후보
현장 실행은 SIGINT 후 `terminate called without an active exception`, exit -6. 현재 /var/crash에 해당 limo_base core는 발견되지 않았고 journal에서 확정 stack은 없다. 원본 소스상 빈 소멸자 후 joinable `std::thread` 소멸은 `std::terminate`를 유발하는 강한 가설이다. read는 blocking VMIN=1, keep_running_은 원본 루프에서 사용되지 않는다. 통신 실패 시 open 오류는 `exit(-1)`; serial error/EOF는 원본에서 계속 loop한다. ROS shutdown 뒤 reader가 context와 경쟁할 위험과 teardown 순서는 별도 검증 필요. Astra 결함과 구별한다.

`candidate/`는 원본과 별도의 제안: 상태 stamp에 초→ns 변환 적용(측정 시각으로 둔갑하지 않음), read 전에 100ms poll, 종료 플래그 및 reader join, fd 초기값 -1. 동시 close 없이 reader를 join한다. 이것은 격리 시험 후보이며 드라이버 교체·펌웨어 변경 없음. poll 후 read가 장치 결함으로 무한 차단될 가능성, HUP/POLLIN 경합, partial frame, UART 오류, callback과 ROS context 경쟁, 반복 초기화 및 전달 중 종료, thread 예외, 전원 손실은 실제 검증되지 않아 배포 금지. init/open 실패는 기존 exit(-1) 동작을 유지한다.

합성 PTY, ROS_DOMAIN_ID=231, ROS_LOCALHOST_ONLY=1 및 명령 토픽 격리로 기기 없이 실행. 로컬 원본 바이너리는 실차 바이너리 해시와 다르며 같은 source 기반 과거 빌드다. 원본 스트리밍 시 상태 표본 stamp `1.795673286 s` 대 system epoch `1795673286 s`, SIGINT exit -6 재현. 후보 스트리밍 시 상태 stamp `1795673289.622030080 s`, 관측 age 약 0.000 s, exit 0; 무입력 대기 및 PTY 끊김 각각 exit 0, timeout 없음. 표본·시간은 합성 국소 시험이며 정확도/지연의 일반적 보증이 아니다. 존재하지 않는 장치 경로 초기화는 exit 255로 fail. `build.log`, `*_host_*.log`, `init_failure.log`, `pty_test.py`, diff를 보존했다. ROS graph sandbox 첫 시도는 socket 거부, 이후 승인된 별도 호스트 시험에서 확인했다.

## 다음 실차 시험 계획 — 실행 승인 전
1. 먼저 물리 차단·E-Stop·입회·배터리와 구동 금지 재확인, 기존 boot ID 및 재부팅/USB/kernel 상태 확인. Astra OFF. 드라이버 설치나 센서 기동은 별도 승인.
2. 새 run 경로에 시작 시각, boot ID, clock 동기·`use_sim_time`, `/clock` 존재, CPU/RAM·thermal·배터리·USB 및 프로세스/포트 기준점을 기록한다. 센서 graph의 QoS와 실제 토픽 명을 확인하고 독립 rosbag 및 시스템 샘플러를 가능한 빨리 시작해 각각 소유 PID를 남긴다. 센서 전용 런처와 Gate/Watchdog 상태는 명확히 구별.
3. LiDAR·IMU·wheel·TF·상태의 header stamp, ROS 수신시각, monotonic 수신간격·ROS clock 대조 Data Age, 결측·역행·미래 시각을 동시에 기록한다. ROS sim clock/시계 점프 때 값 해석을 중단하고 steady 간격만 별도 보고한다. `/tf_static` transient-local, rosbag metadata와 실제 토픽별 메시지 개수를 검증한다.
4. 충돌·재부팅·데이터 만료·이상 상태가 생기면 소유 프로세스만 SIGINT, bag을 정상 마감하고 journal·USB·CPU/RAM·온도·boot ID 및 부분 bag을 보존한다. 정상 종료/강제 종료/마감 실패를 각각 표시, 원본 덮어쓰기 금지. 해시 대조와 `ros2 bag info`는 정상 종료한 기록에만 판정하고 부분 기록은 별도 보존한다.
