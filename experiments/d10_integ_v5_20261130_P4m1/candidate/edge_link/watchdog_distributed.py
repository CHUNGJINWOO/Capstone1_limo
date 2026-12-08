"""기존 Motion Watchdog(설치본, 수정 없음)를 분산 구성의 이름으로 실행한다.

문제: 속도 제한의 적용 범위(scope)는 입력 발행 노드 이름으로 정해지며, 표(speed_clamp.SCOPE_BY_NODE)에는 velocity_smoother와
manual_mapping_teleop만 있다. 분산 구성의 입력 발행자는 edge_command_gate라 범위가 None이 되고, 승인된(더 낮은) 제한이 적용되지
않고 정적 상한만 남는다. 여기서는 그 표에 **한 항목**(edge_command_gate → 'auto', Nav2 명령이 지나오는 경로)만 더한 뒤 원본 main을
부른다. Watchdog 판정 코드는 바꾸지 않는다. 원본 반영 여부는 담당자 검토 대상이다.
"""
import sys

from limo_robot_agent import motion_watchdog, speed_clamp

speed_clamp.SCOPE_BY_NODE.setdefault('edge_command_gate', 'auto')     # motion_watchdog가 같은 dict 객체를 참조한다
assert motion_watchdog.SCOPE_BY_NODE.get('edge_command_gate') == 'auto'

if __name__ == '__main__':
    sys.exit(motion_watchdog.main())
