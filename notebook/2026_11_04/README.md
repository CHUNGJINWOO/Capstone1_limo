# 2026-11-04 LIMO 시험 파일

기존 LIMO 구성은 `capstone_ws_10_21`을 기준으로 확인했다. 원래 로봇 패키지와 이전 날짜 보관본은 수정하지 않았다. 오늘 새 시험 패키지에는 실행 호환성·메타데이터 수정, 무제한 세션 지원, 자동 위치 추정 후 이어 맵핑 기능을 추가했다.

## 기능별 분류

| 분류 | 패키지 | 역할 |
|---|---|---|
| 01_자동맵핑 | limo_auto_mapping, limo_mapping_interfaces | Python 자동 맵핑·지도 저장·수동/자동 재위치 추정 후 이어 맵핑 |
| 02_기존탐색_middle | limo_mapping_explore, limo_mapping_explore_msgs | 기존 C++ 목표/블랙리스트 기준을 middle로 변경한 비교용 복사본 |
| 03_공통시험_RPP_BT | limo_onboard_trials | C++ centroid/middle 및 DWB/RPP·복구 동작 비교용 launch·설정 |

전체 분류본은 5패키지 51파일이다. Python만은 01, C++ middle/RPP 비교는 02+03을 사용한다. 03은 모든 기능의 공통 의존성이 아니며 Python 자동 맵핑에는 필요 없다. 03의 현재 메타데이터가 middle 의존성을 선언하므로 RPP 비교 설치도 02+03을 함께 사용한다.

## 이번 자동 위치 추정 업데이트

이미 앞선 배치본을 로봇에 설치했다면 **AUTO_LOCALIZATION_UPDATE.zip의 8파일만** 같은 경로로 합친다. 새 파일 4개와 기존 새 시험 패키지의 수정 파일 4개다. 새 setup.py/package.xml도 반영해야 한다. 원래 limo_capstone·explore_lite·드라이버는 교체하지 않는다.

- 자동 위치 추정 실행·정지·저장 안내 (공개본 미포함)
- 이번 8파일의 복사 경로 (공개본 미포함)
- 전체 분류본 51파일의 복사 경로 (공개본 미포함)
- 기본 탐색·기존 C++·RPP 비교 실행 안내 (공개본 미포함)

처음 설치할 때는 각 분류의 LIMO_COPY/capstone_ws/src 안에 있는 패키지 폴더 전체를 로봇 ~/capstone_ws/src 바로 아래에 넣는다. 분류 폴더 자체, 설명, records, 업데이트 묶음을 패키지 중복 사본으로 넣지 않는다. 기존 src 전체를 교체하지 않는다.

## 검증 범위

노트북에서 두 패키지 빌드, 순수 로직·launch 검사와 실제 ROS 토픽/서비스에 모의 AMCL/SLAM을 연결한 검사를 수행했다. 관련 검사 46개 통과, 실제 AMCL 합성 지도 위치 추정 검사 1개 통과. AMCL 종료 후 실제 SLAM까지 연결한 전체 통합 시험은 수행하지 않았다. 상세 결과는 records/AUTO_LOCALIZATION_VERIFICATION.json에 기록한다. 이 검사는 실제 C103에서 위치를 찾았거나 LIMO가 주행했다는 증거가 아니다.

자동 위치 추정 중 스스로 회전/주행하지 않는다. 위치 추정이 모호하거나 실패하면 맵핑을 시작하지 않는다. 통과하더라도 비슷한 장소의 오인식을 완전히 배제할 수 없으며 RViz에서 검토한 뒤 Action을 요청한다. 유리벽 검출/금지 구역, 가까운 탐색 목표 즉시 성공 처리 개선은 이번 변경에 포함하지 않았다.

## 보존 및 변경 기록

- 2026_11_03 보관본 유지. 분류 당시 47파일과 같았으나 오늘 정정 이후 달라졌다.
- false→False는 use_composition 값 두 곳에만 적용했다.
- 새 Python 패키지 두 개의 잘못된 ament_python buildtool 의존성 제거.
- max_duration_sec=0은 전체 세션 시간 제한 없음. 다른 감시·취소·완료는 유지.
- 자동 위치 추정 수정 직전 Python 패키지는 records/before_auto_localization/에 보관.
- 파일 해시: records/CLASSIFICATION_MANIFEST.json, 이번 변경분: records/AUTO_LOCALIZATION_UPDATE_MANIFEST.json.
- 테스트·검증 기록·백업은 로봇에 복사하지 않는다. build/install/log는 묶음에 넣지 않는다.
