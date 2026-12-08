# 기존 C++ 탐색기 middle 수정본

LIMO_COPY/capstone_ws/src 안의 두 패키지 전체를 ~/capstone_ws/src/에 넣는다. 기존 explore_lite는 교체하지 않는다.

- limo_mapping_explore: 기존 C++ 탐색기 복사본. 목표 선택·블랙리스트 검사에 centroid 대신 middle 사용, 독립 패키지·메시지 이름 적용.
- limo_mapping_explore_msgs: 상태 메시지용 복사 패키지.
- src/include: 소스·헤더, launch/config: 실행·설정, CMakeLists.txt/package.xml: 빌드·의존성, LICENSE: 라이선스.

안내된 exploration_trial.launch.py는 03_공통시험_RPP_BT에 있으므로 03도 함께 옮긴다. Python 자동 맵핑의 마진 재시도와 자동 저장 기능은 이 C++ 탐색기에 연결되어 있지 않다.

선택 빌드: colcon build --packages-select limo_mapping_explore_msgs limo_mapping_explore limo_onboard_trials --cmake-args -DBUILD_TESTING=OFF
