# 비계측 격리 빌드 — 배포 금지

동일 후보 소스로 노트북 x86-64 ROS Humble 기반 전체 CMake 타깃 컴파일·링크 완료. `libastra_camera.so` SHA-256 `2d2a84e8dbcf9cedc8da3ae6fa9013c4fe55f7039ea643629fe19b5d8f259b6c`, Build ID `d9e889aa5953c5087d42698578935b26e3b665cf`; `list_devices_node` SHA-256 `62fc2756f2c488294a73bbb5a92ac0a77a3097d13b4b63d876573a1a3441ee20`. 기존 CMakeLists는 Debug를 설정하므로 실제 컴파일 옵션은 `-g -fPIC -Wall -Wextra -Wpedantic`과 격리 magic_enum/libuvc include다. ASan/UBSan 비계측, 최적화 릴리스 빌드가 아니다. `configure.log`, `build.log` 보존. 복사된 카메라 ROS 의존성·기존 노트북 메시지/라이브러리를 사용했다. 9개 메시지 정의는 실차 원본과 해시 일치. `/tmp` 의존성 경로를 지정한 ldd에서는 미해결 항목이 없었으나 런타임/실차 ABI 전체 검증은 아니다.

ABI 주의: `OBCameraNode` 크기는 기존 2880 바이트 → 후보 2928 바이트로 변경(추가 mutex/상태). SONAME은 동일하므로 이 결과만으로 바이너리 호환을 주장하거나 기존 .so를 교체하면 안 된다. 동적 심볼 이름 대조에서 이전 기호의 누락은 관찰되지 않았으나 클래스 layout 변경·추가 심볼을 포함한 완전 ABI 검증은 미완. 빌드 의존성의 ROS 라이브러리 및 플러그인 연계·OpenNI callback·생성자 예외·반복 종료는 격리 실행과 안전 검토 전 미검증. 기존 설치본 덮어쓰기 금지, `/tmp` 등 완전히 별개 overlay 후보에서 경로·환경 및 의존성을 검토하고 테스트 계획을 승인받기 전 실차 실행 금지.
