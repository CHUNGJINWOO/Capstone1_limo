"""[V3 구조 정리 2026-11-29] Central 그래프의 프로세스 종료 정책 — "하나가 죽으면 전부 닫는다"를 영향 범위가 정해진 규칙으로 바꾼다.

묶음
  drive   : 목표 게이트, Nav2(controller·planner·smoother·behavior·bt_navigator·waypoint_follower·velocity_smoother·주행용 lifecycle manager),
            감독 브리지, Frontier. 주행 권한(authorization)·속도·목표를 만드는 프로세스.
  prereq  : 주행이 기대는 인지·연결 프로세스 — D3 ingress(Fence), tf_audit(TF 권한 감시), SLAM 또는 AMCL·map_server(+ D3 lifecycle),
            central_local(센서 입력·명령 출력 IPC). 이것이 죽으면 주행 근거가 없어진다.
  other   : depth 디코더·depth 전달, 장애물 기억, 지도 체크포인트, 재생 입력 등. 죽어도 다른 프로세스를 닫지 않는다.
규칙
  drive 또는 prereq 하나가 종료되면 → **drive 묶음 전체를 종료**한다(위험할 수 있는 Nav2·게이트를 남기지 않는다 = 종료 수단 유지).
  prereq·other는 남는다(지도·기록·센서 수신 유지). other의 종료는 기록만 한다.
  구동 차단은 이 정책에 의존하지 않는다: drive 묶음이 없어지면 binder의 authorization이 0.3 s 안에 끊기고, Edge 명령 유효 400 ms·
  승인 2 s가 지나 정지한다(기존 경로). 이 정책은 '남은 프로세스가 주행을 다시 만들 수 없게' 하는 격리 수단이다.
이 모듈은 launch를 import하지 않는 순수 함수(classify·should_stop_drive)와, launch용 처리기 생성 함수(handlers)로 나뉜다.
"""
from __future__ import annotations

import os
from typing import Iterable, List, Sequence

DRIVE_EXECUTABLES = ('controller_server', 'planner_server', 'smoother_server', 'behavior_server', 'bt_navigator',
                     'waypoint_follower', 'velocity_smoother', 'explore')
DRIVE_SCRIPTS = ('goal_gate_node.py', 'watchdog_bridge.py')
PREREQ_EXECUTABLES = ('async_slam_toolbox_node', 'sync_slam_toolbox_node', 'amcl', 'map_server', 'tf_audit', 'ekf_node')
PREREQ_SCRIPTS = ('central_ingress.py', 'central_local.py', 'ekf_input_adapter.py')
DRIVE_LIFECYCLE = 'lifecycle_manager_navigation'
PREREQ_LIFECYCLE = 'd3_lifecycle'


def classify(cmd: Sequence[str], frontier_executable: str = '') -> str:
    """명령줄 토큰으로 묶음을 정한다. 모르는 것은 'other'(닫지 않는 쪽이 아니라 '다른 프로세스를 닫지 않는' 쪽이며,
    주행을 만들 수 없는 프로세스만 여기에 와야 한다 — 새 주행 프로세스를 추가하면 이 표에 넣어야 한다)."""
    tokens = [str(t) for t in cmd]
    names = {os.path.basename(t) for t in tokens}
    if frontier_executable and os.path.realpath(frontier_executable) in {os.path.realpath(t) for t in tokens if t.startswith('/')}:
        return 'drive'
    if names & set(DRIVE_SCRIPTS) or names & set(DRIVE_EXECUTABLES):
        return 'drive'
    if 'lifecycle_manager' in names:
        joined = ' '.join(tokens)
        if DRIVE_LIFECYCLE in joined:
            return 'drive'
        if PREREQ_LIFECYCLE in joined:
            return 'prereq'
        return 'drive'                     # 어느 쪽인지 모르는 lifecycle manager는 주행 쪽으로 본다(닫히는 방향)
    if names & set(PREREQ_SCRIPTS) or names & set(PREREQ_EXECUTABLES):
        return 'prereq'
    return 'other'


def should_stop_drive(kind: str) -> bool:
    return kind in ('drive', 'prereq')


def drive_members(all_cmds: Iterable[Sequence[str]], frontier_executable: str = '') -> List[Sequence[str]]:
    return [c for c in all_cmds if classify(c, frontier_executable) == 'drive']


def handlers(frontier_executable: str = ''):
    """launch 처리기: 모든 프로세스의 종료를 받아 규칙대로 drive 묶음을 종료한다(launch import는 여기서만)."""
    from launch.actions import LogInfo, RegisterEventHandler, EmitEvent
    from launch.event_handlers import OnProcessExit
    from launch.events.process import ShutdownProcess

    def cmd_of(action):
        details = getattr(action, 'process_details', None) or {}
        return details.get('cmd') or []

    def is_drive(action):
        return classify(cmd_of(action), frontier_executable) == 'drive'

    def on_exit(event, context):
        kind = classify(cmd_of(event.action), frontier_executable)
        name = (getattr(event.action, 'process_details', None) or {}).get('name', '?')
        if not should_stop_drive(kind):
            return [LogInfo(msg='[V3 수명] %s(%s) 종료 rc=%s — 다른 프로세스는 유지' % (name, kind, event.returncode))]
        return [LogInfo(msg='[V3 수명] %s(%s) 종료 rc=%s — 주행 묶음 종료, 인지·맵핑·기록 유지' % (name, kind, event.returncode)),
                EmitEvent(event=ShutdownProcess(process_matcher=is_drive))]

    return [RegisterEventHandler(OnProcessExit(on_exit=on_exit))]
