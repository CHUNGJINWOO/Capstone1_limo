> 자동 위치 추정 추가: 현재 전체 분류본은 51파일이다. 기존 설치에는 AUTO_LOCALIZATION_UPDATE.zip의 8파일(추가 4·수정 4)만 반영한다. 새 실행법과 한계는 AUTO_RESUME_ON_LIMO.md (공개본 미포함)를 먼저 읽는다. 아래의 초기 분류·이전 검사 기록은 당시 상태를 설명한다.

# Python 자동 맵핑

LIMO_COPY/capstone_ws/src 안의 limo_auto_mapping과 limo_mapping_interfaces 폴더 전체를 ~/capstone_ws/src/에 넣는다. 기존 limo_capstone 등은 그대로 둔다.

- server.py: Action·탐색 회차·마진 재시도·복구·저장 관리
- explorer.py: Nav2 목표 전송·진행 감시
- frontier.py: Python 탐색 경계·후보 선택
- policy.py: 좌표 변환·마진 조건 검사
- AutoMapping.action: 요청·피드백·결과 형식
- launch/config: 실행 조합·설정
- setup.py/setup.cfg/package.xml/resource/__init__.py/CMakeLists.txt: 설치·패키지 인식·인터페이스 생성
- UPSTREAM_LICENSE: 참고 오픈소스 라이선스

C++ middle과 별도 구현이다. 다단계 마진 목록은 없으며 조건부 축소 재시도는 1회다. 실행은 상위 RUN_ON_LIMO.md의 Python Action 절을 따른다.

선택 빌드: colcon build --packages-select limo_mapping_interfaces limo_auto_mapping --cmake-args -DBUILD_TESTING=OFF

자동 위치 추정 추가 파일은 resume.py(실행 순서·전환), localization.py(공분산·scan 정합·근방 보정), auto_resume.launch.py(실행 진입점), relocalization.yaml(검사 기준)이다. 기존 setup.py에 resume_mapping 실행 항목을 추가했으며 package.xml에는 std_srvs·lifecycle_msgs·nav2_amcl 의존성을 추가했다.
