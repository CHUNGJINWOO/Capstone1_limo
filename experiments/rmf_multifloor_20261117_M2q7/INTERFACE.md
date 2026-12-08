# 다층 시험 연결 경계

기존 Fleet Server MapRegistry의 facility/building/floor/map_versions 및 active pointer를 재사용한다. `floor_bundle.template.yaml`은 층별 Keepout·초기 위치·RMF 변환·승강기 접점을 연결하는 미완성 별도 시험 입력이며 운영 Registry DB 변경이 아니다. 좌표와 해시가 비어 있는 항목은 미검증이고 운행 준비가 아니다. Map Registry 업로드는 UNVERIFIED 그대로 두며 활성화/검증 권한은 기존 정책을 따른다.

Simulator backend는 `rmf_lift_msgs/LiftRequest` `/lift_requests`와 `LiftState` `/lift_states`를 사용하는 SIM_ONLY다. lift_name, session_id, destination_floor, request_type, door_state와 생성 시각을 보존한다. 요청 성공이 도착을 의미하지 않으며 독립적인 현재 층·motion STOPPED·door OPEN·session 일치를 확인한다. 시간 초과, session 불일치, 통신 손실은 UNKNOWN으로 두고 승차·하차를 금지한다. 재시작 뒤 이전 session의 명령을 재개하지 않는다.

실제 API backend는 별도 인터페이스만 제안하고 미구현·비활성이다. 인증, 독점 lease, 출입 안전 감지, 실제 상태·시간, 오류 및 긴급 권한이 확정되기 전 실제 호출을 연결하지 않는다. 향후 단일 Fleet Server가 소유권을 유지해야 한다.

목표 순서: 로비 도착 및 terminal → 다른 목표 차단 → session 획득 및 문/층 확인 → 승차 및 공간 점유 확인 → 목적 층 상태 확인 → 기존 Nav2 정지·층별 map 버전 전환 → 재위치추정 및 TF/scan 검증 → 하차·terminal → session 종료. 빈 status나 타이머만으로 idle이나 위치 확인을 대체하지 않는다. 본 저장소에서 이 순서의 실제 Nav2/Agent 구현 및 종단 검증은 미완료다.
