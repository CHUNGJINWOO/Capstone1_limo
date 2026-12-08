# r3 동시성 정적 검토 — 2026-11-26

- `motion_mode_`는 시스템 상태 수신 리더에서 atomic store, executor Twist callback 및 리더 odom 출판에서 atomic load. UNKNOWN은 첫 유효 상태까지 명령 차단하며 잘못된 모드는 UNKNOWN으로 돌아간다. 이는 mode 한 변수의 data race 해결이며 상태 신선도 보장은 아니다.
- `keep_running_`, `link_lost_`, frame 시각과 통계 카운터는 atomic. destructor는 정지 플래그 후 reader join. 종료와 ROS shutdown 중 실제 하드웨어 write/리더 상호작용은 PTY 이외 미검증.
- IMU 데이터, yaw·odom 적분 및 frame 파서 상태는 현재 reader 한 스레드에서 사용된다. 파서의 함수 정적 상태는 인스턴스 간 공유되므로 동일 프로세스에서 여러 드라이버를 만들면 안전하다고 볼 수 없다. 현 사용은 단일 실행 파일·단일 객체 기준이다. 비동기 accel/gyro/euler 프레임은 동일 측정 시점 보장이 없다.
- `stale_reported_`는 timer callback 소유, 설정은 구성 후 불변. 단일 스레드 ROS spin 및 노드 생명주기를 전제로 한다. 별도 multi-thread executor로 바꿀 경우 callback 간 공유 및 실행 순서를 재검토해야 한다. throttle clock/ROS/DDS 라이브러리의 내부 동시성은 이 코드 검토와 ASan/UBSan으로 증명되지 않는다.
- `port_`는 생성 시 구성되고 reader는 read/poll, executor는 write를 병행한다. fd 유효 기간은 reader join 이후 종료를 전제로 하지만 통신 단절·부분 write·동시 종료의 펌웨어 응답은 미확인. writer는 부분 전송량을 보고하지 않아 남은 프레임과 후속 명령 처리 보장을 할 수 없다.
- r3 TSan은 미실시. 기존 r2 TSan 결과를 r3에 적용하지 않는다. ASan/UBSan은 data race 검출기가 아니다. 반복·부하가 모든 경합을 입증하지 않는다.
