"""limo_profile — 실행 프로파일·공통 설정 계약 라이브러리(limoctl의 본체).

모듈: schema(키·타입·단위·범위), config(병합·우선순위·안전 floor·호환성·Effective Configuration·해시), plans(프로파일 → 기존 도구 실행 계획),
preflight(실행 전·실행 직후 점검), rosgraph(ROS 그래프 읽기 전용 조회), runner(up/status/down 소유권 관리).
표준 라이브러리 + PyYAML(ROS 2 Humble에 포함)만 쓴다 — 새 설정 프레임워크·외부 의존성을 들이지 않는다.
"""
