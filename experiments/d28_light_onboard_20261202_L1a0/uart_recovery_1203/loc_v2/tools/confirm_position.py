#!/usr/bin/env python3
"""[12-03 loc_v2, 운용자 도구] 입력 단절 뒤 지도 위치를 '사람이 눈으로 확인'했음을 관문에 알린다. LIMO에서 대화형으로만 실행한다.

학습 메모
  * AMCL 확정은 틀린 곳에서도 통과한 기록이 있다. 그래서 마지막 판단은 웹 지도(또는 RViz)의 로봇 위치·방향을 실제와 비교한 사람이 한다.
  * 이 확인만으로 움직이지 않는다. 안전 래치 해제와 새 임무는 따로다.
  * 한계: 평문 토픽이라 같은 DDS 도메인의 다른 발행자가 흉내낼 수 있다(접근 통제가 아니라 절차 확인).
사용: confirm_position.py
"""
import json
import sys
import time

import rclpy
from std_msgs.msg import String


def main():
    if not sys.stdin.isatty():
        sys.exit('대화형 터미널에서만 실행합니다(자동 확인 금지)')
    rclpy.init()
    node = rclpy.create_node('operator_position_check')
    latest = {}
    node.create_subscription(String, '/localization/status', lambda m: latest.update(json.loads(m.data), at=time.monotonic()), 10)
    pub = node.create_publisher(String, '/localization/operator_check', 10)

    def spin(secs, until=lambda: False):
        end = time.monotonic() + secs
        while time.monotonic() < end and not until():
            rclpy.spin_once(node, timeout_sec=0.1)
        return until()

    if not spin(5, lambda: 'localization' in latest):
        sys.exit('/localization/status 없음')
    if latest.get('localization_need') != 'OPERATOR_CHECK':
        sys.exit(f"지금은 확인 단계가 아닙니다: {latest.get('localization')} need={latest.get('localization_need')}")
    shown = {k: latest[k] for k in ('localization_boot', 'localization_epoch', 'localization_pose_stamp', 'localization_pose')}
    x, y, yaw = shown['localization_pose']
    print(f'끊김 사유: {latest.get("localization_reason")}')
    print(f'설정한 초기 위치: x={x} m, y={y} m, 방향={yaw} rad')
    print('웹 지도에서 지금 로봇 위치·방향이 실제와 같은지, 벽과 LiDAR가 겹치는지 확인하세요.')
    word = f"same-{shown['localization_epoch']}"
    if input(f'같으면 {word} 를 입력(그 밖은 취소): ').strip() != word:
        sys.exit('취소')
    spin(0.5)
    if latest.get('localization_need') != 'OPERATOR_CHECK' or latest.get('localization_pose_stamp') != shown['localization_pose_stamp']:
        sys.exit('묻는 동안 상태가 바뀌었습니다. 다시 확인하세요')
    msg = String(data=json.dumps({'gate_boot': shown['localization_boot'], 'epoch': shown['localization_epoch'],
                                  'pose_stamp_ns': shown['localization_pose_stamp']}))
    spin(3, lambda: pub.get_subscription_count() >= 1)
    pub.publish(msg)
    ok = spin(4, lambda: latest.get('localization') == 'VALID')
    print('위치추정 VALID. 안전 래치 해제와 새 임무는 따로 하세요.' if ok else f"VALID가 되지 않음: {latest.get('localization_need')}")
    sys.exit(0 if ok else 1)


main()
