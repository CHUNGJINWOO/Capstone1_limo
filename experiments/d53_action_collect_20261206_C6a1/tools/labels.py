"""행동·명령·정지 원인·기록 목적의 공통 이름. 기록기(cue.py)와 검사기(check_actions.py)가 같은 목록을 본다.

학습 메모: 이름을 한 곳에 두면 현장에서 친 글자와 사후 검사의 판정 규칙이 어긋나지 않는다. 여기의 값은 특정 AI 모델의
입력 형식이 아니다. OmniVLA·NoMaD·지형 모델 형식은 원본(영상·bag·cue)에서 별도 변환기로 만든다.
"""

# 행동 코드: 사용자 12-06 지시의 목록. ramp 는 안전 확인 근거를 적은 세션에서만 연다(강제 대상이 아니다).
BEHAVIORS = {
    'straight': '직진',
    'turn_left': '좌회전',
    'turn_right': '우회전',
    'rotate': '제자리 회전',
    'hold': '정지 상태 유지',
    'start': '정지 후 출발',
    'goal_stop': '목적지 도착 후 정상 정지',
    'command_stop': '이동 중 명시적 정지 명령',
    'obstacle_stop': '장애물 앞 정상 정지',
    'same_scene': '같은 장면에서 다른 목적지·방향 명령',
    'detour': '장애물 우회',
    'narrow': '좁은 통로',
    'ramp': '경사로(안전 확인된 경우만)',
}

COMMAND_TYPES = ('go', 'turn_left', 'turn_right', 'rotate', 'stop', 'resume', 'hold', 'goal', 'avoid', 'narrow', 'ramp')

# 정지 원인: 학습 감독으로 쓸 수 있는 '정상 정지'와 안전·고장 정지를 섞지 않는다.
STOP_CAUSES = {
    'command_stop': '명령에 의한 정상 정지',
    'goal_arrival': '목적지 도착 정상 정지',
    'hold': '정상적인 정지 유지',
    'obstacle_safety': '장애물 안전 정지(소프트웨어 관문·충돌 감시)',
    'obstacle_operator': '장애물 앞 운전자 정지(리모컨. 로그만으로 장애물은 확인 불가)',
    'localization': '위치 추정 실패',
    'comm_uart': '통신·UART/MCU 장애',
    'operator_estop': '운전자 긴급정지',
    'battery': '배터리',
    'watchdog_no_progress': '진행 없음 감시 정지',
    'time_limit': '시간 제한',
    'safety_latch': '안전 관문 래치(센서·감시 사유. 장애물 정지가 아님)',
    'collection_fail': '수집 실패(녹화·카메라·발열 등)로 중단',
    'unknown': '원인 모름',
}

PURPOSES = {
    'train': '학습',
    'devval': '개발 및 검증',
    'final': '독립 최종 시험',
    'failure': '실패 분석',
    'terrain': '지형 및 센서 연구',
}

# 정상 정지·도착의 학습 정답이 될 수 있는 원인. 나머지(안전·고장·수집 실패)는 정답에 넣지 않는다.
NORMAL_CAUSES = ('command_stop', 'goal_arrival', 'hold')

# 이미 학습·개발 자료가 있는 장소(12-04·12-05 H107, MC 3F). 같은 장소의 새 기록은 '독립 최종 시험'이 될 수 없다.
SEEN_PLACES = ('h107', 'mc3f', 'mc_3f', 'mc-3f', 'mc')

MODES = {'nav': 'Nav2 목표(웹 관제)', 'rc': '리모컨 수동 주행(소프트웨어 안전 관문을 거치지 않음)'}
