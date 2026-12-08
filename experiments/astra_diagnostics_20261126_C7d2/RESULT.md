# Astra 점군 및 종료 오류 조사 — 2026-11-26

물리 장치 재실행·실차 배포 없음. 원본과 기존 후보 및 180초 기록 보존. 시험 기록 (공개본 미포함).

## 점군 경로와 증거 수준
- Depth 드라이버는 수신 프레임에서 Image와 CameraInfo에 같은 호스트 `node_->now()` stamp를 부여해 발행한다. 각각 640×400 `16UC1`, CameraInfo. 기존 observer 수신 2812/2813건, 15.650/15.656 Hz, 공통 stamp 2811개, 역행 0. 이는 **observer 수신 결과**이며 드라이버 내부 원본 frame·발행 횟수와 하드웨어 측정 지연이 아니다.
- XYZ 컴포넌트는 image_transport `create_camera_subscription`으로 depth/image_raw와 camera_info를 매칭한다. input QoS는 SensorDataQoS, queue_size 기본 5이며 CameraInfo publisher는 best effort depth 1이다. 콜백 횟수·매칭 실패·queue drop은 미계측. 출력 cloud header는 depth stamp를 복사한다.
- 콜백은 카메라 모델 갱신 후 256,000개 depth 픽셀을 순회해 XYZ 변환, `setPointCloud2FieldsByString("xyz")`, publish한다. 실제 point_step 16이므로 4,096,000 bytes/메시지(직렬화 메타데이터 제외), depth 이미지는 512,000 bytes. XYZ callback 실행시간과 실제 publisher 호출 횟수·주기는 미기록. 일치하는 observer 수신 stamp 581/581개는 depth와 CameraInfo 양쪽에도 존재한다. 나머지 2231개가 매칭·변환·발행·전송·observer 중 어디에서 소실됐는지는 알 수 없다.
- `/camera/depth/points` publisher는 SensorDataQoS. observer도 SensorDataQoS이며 image·CameraInfo·PointCloud를 단일 rclpy `spin_once` executor에서 처리한다. subscriber는 수신 시 큰 메시지를 역직렬화하고 다른 콜백도 처리하므로 측정 영향은 가능한 가설이다. 실제 per-thread CPU, 처리·역직렬화 시간, endpoint QoS depth와 DDS 전송 통계는 수집하지 않았다. 전체 CPU 평균 2.8%, 최대 25%는 코어별 또는 스레드별 포화 여부를 증명하지 않는다.
- observer 측 XYZ 3.237 Hz·최대 gap 3.387 s는 **발행 주기가 아니다**. 동일 프로세스 컴포넌트지만 launch에서 `use_intra_process_comms` 활성 선언은 찾지 못했다. FASTRTPS_DEFAULT_PROFILES_FILE 및 실행 당시 SHM 설정은 기록되지 않아 기본 설정으로 단정하지 않는다.
- 기존 가상망 Fast DDS 대용량 실험 (공개본 미포함)은 1~2 MB BestEffort 수신 손실과 SHM 16 MiB 개선을 관측했다. Depth Codec (공개본 미포함)도 큰 메시지의 손실을 기록했다. 본 4.096 MB 실제 점군의 원인이나 최적 설정을 증명하지 않는다. 전역 DDS 설정 변경 및 Safety timeout 완화 없음.

## 종료 오류
원본·후보 `dynamic_params.cpp`는 동일하다. `Parameters::~Parameters()`가 `param_functions_`의 각 이름에 `node_->undeclare_parameter()`를 호출하고 `InvalidParameterTypeException`을 ERROR로 기록한다. `setParam`/`setParamT`는 기본 descriptor로 정적 타입 선언하거나 이미 선언된 파라미터를 재사용하고, 등록 함수 목록에는 양쪽이 모두 들어간다. 따라서 목록만으로 이 객체가 선언을 소유한다고 볼 수 없다.

동일 노트북 ROS Humble에서 장치가 없는 격리 루프백 네임스페이스의 C++ 실험 `probe.cpp`는 정적 `int` 파라미터에 대해 콜백 유무 양쪽 모두 `cannot undeclare an statically typed parameter`를 재현했다. 결과: `plain exception` 및 `callback exception` 동일. 최초 실행은 read-only ROS 로그 경로, 두 번째는 ROS 라이브러리 환경 미설정, 세 번째는 샌드박스 네트워크 및 도메인 설정으로 실패했고 수정 후 격리 시험 성공. 이는 현재 설치된 Humble 동작과 현장 27건의 일치 근거다. 로봇의 정확한 바이너리 빌드 버전과 모든 예외 원인까지 독립 확인한 것은 아니다.

`ParametersBackend`는 등록 callback handle을 보유하고 자신의 소멸자에서 제거한다. `Parameters` 소멸자 본문이 먼저 실행되므로 undeclare 시 callback은 아직 등록돼 있다. 관측된 정적 타입 예외는 콜백 유무와 무관하게 재현됐다. Factory는 Node 자신을 Parameters에 전달하고 shared_ptr로 보유한다. device 연결·해제, listener·timer와 camera node가 공유하는 수명 및 callback 동시성은 별개로 미해결. 프로세스 SIGINT 종료와 살아 있는 container에서 component unload/reload는 서로 다르며 후자는 미시험이다.

## 최소 변경 및 추가 시험 제안
- **종료**: 정적 파라미터를 강제로 undeclare하지 않는 방향을 검토하되, factory 노드 자체가 소멸할 때 소유 파라미터와 콜백을 안전하게 정리하고 살아 있는 노드에서 Parameters만 재생성하거나 component unload/reload할 때 남은 선언과 callback 참조가 일관적인지 먼저 확인한다. 단순히 ERROR를 숨기거나 모든 예외를 무시하거나 dynamic_typing을 일괄 활성화하지 않는다. 기존 NULL 접근 수정은 보존한다. 현재 생명주기 계약이 미확정이라 안전한 최소 패치를 확정하지 않았으며 실제 소스는 수정하지 않았다.
- **점군**: 실차 재실행 승인 전 오프라인 합성 이미지·CameraInfo를 별도 격리 환경에서 실제 XYZ 컴포넌트에 넣고 콜백 진입/매칭, 변환 시작·종료, publish 직전, subscriber C++/Python 수신을 같은 steady clock 및 stamp/sequence로 기록한다. observer 없음/경량 C++/현행 Python, CameraInfo 연속/지연·유실, raw depth/4.096 MB cloud, default/격리 SHM 16 MiB와 intra-process를 각각 대조한다. ROS QoS·queue·DDS profile과 메시지 크기·스레드별 CPU 및 드롭을 기록하고 실행 설정을 해시로 남긴다. `/tmp` 격리 및 새 run ID를 쓰며 기존 운영 프로파일을 건드리지 않는다.
- 실차에서 추가 센서 실행은 별도 승인 후, 분리 계측으로 관측 영향과 실제 발행/수신·Depth filter freshness·Safety READY를 확인한다. 그 전에는 Base 통합·주행을 진행하지 않는다. Safety Gate·1.25초 timeout은 변경하지 않는다.
