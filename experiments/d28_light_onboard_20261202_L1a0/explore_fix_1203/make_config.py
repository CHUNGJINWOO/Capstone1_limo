#!/usr/bin/env python3
"""A(설정) 후보를 12-03 배포 설정에서 정확한 치환으로 만든다. 원본은 읽기만 한다.

학습 메모
  * 파일을 손으로 고치면 '무엇이 달라졌는지'를 잃는다. 치환 하나마다 원문이 정확히 한 번 있어야 하며 아니면 실패한다.
  * BT 파일 경로는 yaml에 절대경로로 들어가야 하므로 묶음 위치(BUNDLE)를 인자로 받는다.
사용: make_config.py <배포 묶음> <출력 폴더(config)> <BT 폴더(yaml에 적을 절대경로)>
"""
import sys
from pathlib import Path

src, out, bt = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]).resolve()


def sub(text, old, new, count=1):
    assert text.count(old) == count, (old, text.count(old))
    return text.replace(old, new)


nav = (src / 'config/nav2_light_rot_1202.yaml').read_text()
# ① RPP 제자리 회전 각가속도: 정지 상태의 첫 명령 = max_angular_accel / controller_frequency(15 Hz) → 2.5→0.167, 6.0→0.40 rad/s.
#    회전 속도 상한(rotate_to_heading 0.45, smoother ±0.45·가속 1.5, 안전 노드 0.5)은 그대로다.
nav = sub(nav, 'max_angular_accel: 2.5', 'max_angular_accel: 6.0')
# ② 진행 판정: 평행이동 또는 방향 변화(0.5 rad)를 진행으로 본다(Humble nav2_controller에 설치된 플러그인).
i = nav.index('    progress_checker:\n'); j = nav.index('    general_goal_checker:\n')
block = nav[i:j]
block = sub(block, 'nav2_controller::SimpleProgressChecker', 'nav2_controller::PoseProgressChecker')
block = sub(block, 'required_movement_radius:', 'required_movement_angle: 0.5\n      required_movement_radius:')
nav = nav[:i] + block + nav[j:]
# ③ 복구 BT에서 BackUp 제거(후진은 smoother·안전 노드가 이미 막아 항상 실패했다). 후진 금지 정책은 바꾸지 않는다.
lines = [ln for ln in nav.split('\n') if 'default_nav_to_pose_bt_xml:' in ln]
assert len(lines) == 1
indent = lines[0][:len(lines[0]) - len(lines[0].lstrip())]
nav = sub(nav, lines[0], indent + 'default_nav_to_pose_bt_xml: %s\n' % (bt / 'navigate_to_pose_no_backup.xml')
          + indent + 'default_nav_through_poses_bt_xml: %s' % (bt / 'navigate_through_poses_no_backup.xml'))
(out / 'nav2_light_explore_A.yaml').write_text(nav)

exp = (src / 'config/explore_light_return.yaml').read_text()
a = sub(exp, 'planner_frequency: 0.5', 'planner_frequency: 0.15')
(out / 'explore_A.yaml').write_text(a)
# B = A + 탐색기 코드 개선 켜기. 같은 주기를 써야 코드 변경만의 효과를 볼 수 있다.
b = a.rstrip('\n') + """
    # [12-03 후보 B] 목표 유지·이력 교체(코드 변경). false면 기존 explore_lite 동작 그대로.
    goal_persistence: true
    region_radius: 0.8        # 이 안이면 같은 프런티어 영역
    switch_margin: 1.0        # 새 목표의 비용이 이만큼(또는 switch_ratio 비율) 이상 낮아야 교체
    switch_ratio: 0.3
    min_hold: 10.0            # 목표를 보낸 뒤 최소 유지 시간 s(실패·소멸·위험은 즉시)
    max_goal_time: 120.0      # 한 영역에 쓰는 누적 시간 상한 s
    fail_ttl: 90.0            # 실패 영역 제외 시간 s(실패마다 2배)
    max_fails: 3              # 이 횟수면 지도가 크게 바뀌기 전까지 제외
"""
(out / 'explore_B.yaml').write_text(b)
