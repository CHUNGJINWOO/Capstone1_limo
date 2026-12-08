#!/usr/bin/env python3
"""V1 단일 호스트 Gazebo용 Nav2 매개변수 후보 생성기. 원본 YAML은 읽기만 하고 새 파일을 만든다(이미 있으면 실패).

왜(z1 STALL 분석, 2026-11-30):
  - robot_radius 0.18 m는 LIMO Pro 외접 반경(322×220 mm → 0.195 m)보다 작다. 시뮬 차동 모델의 바퀴 모서리도 0.185 m다.
    costmap이 로봇보다 작은 원으로 여유를 계산하면, 모서리가 닿는 위치가 '통과 가능'으로 남는다. → 0.20 m(보수적인 방향의 변경).
  - 11-22에 시험한 O6(D3 후보): 큰 방향 오차에서는 제자리 회전(use_rotate_to_heading, 0.785 rad), 그리고 회전도 진행으로 인정하는
    PoseProgressChecker(required_movement_angle 0.5 rad). SimpleProgressChecker는 이동 거리만 봐서 5 s 넘는 정상 제자리 회전을
    '진행 없음'으로 중단한다. 후진은 계속 금지(allow_reversing false).
  - RPP use_collision_detection은 11-22 시험(O2)에서 벽 근처 거짓 중단으로 기각돼 켜지 않는다.
바꾸지 않는 것: Safety Gate(stall detector)의 모든 임계값·시간, 속도 상한, 센서 시한, costmap 센서 입력.
단위: m, rad, s.
단계(A/B 비교, 한 번에 하나씩): A = 원본 그대로, B = --o6, C = --o6 --robot-radius 0.20 (D = C + launch safety_pause).
사용: make_v1_sim_params.py <원본 nav2 yaml> <출력 yaml> [--o6] [--robot-radius R]
"""
import argparse
import hashlib
from pathlib import Path

import yaml

LIMO_PRO_HALF_DIAGONAL_M = 0.195          # 322 mm × 220 mm 사각 footprint의 외접 반경(내림)


def apply(config: dict, robot_radius, o6: bool) -> list:
    """원본 dict를 제자리에서 바꾸고 바뀐 항목 목록을 돌려준다. robot_radius None이면 반경은 그대로 둔다.
    원본에 없는 키 경로는 오류(조용히 새로 만들지 않는다)."""
    if robot_radius is not None and not robot_radius >= LIMO_PRO_HALF_DIAGONAL_M:
        raise ValueError('robot_radius %.3f < LIMO 외접 반경 %.3f' % (robot_radius, LIMO_PRO_HALF_DIAGONAL_M))
    changes = []
    for costmap in ('local_costmap', 'global_costmap') if robot_radius is not None else ():
        p = config[costmap][costmap]['ros__parameters']
        old = p['robot_radius']                       # 키가 없으면 KeyError: footprint 방식 설정에는 적용하지 않는다
        if robot_radius < old:
            raise ValueError('robot_radius를 줄이지 않는다: %s %.3f → %.3f' % (costmap, old, robot_radius))
        p['robot_radius'] = robot_radius
        changes.append('%s.robot_radius %.3f -> %.3f' % (costmap, old, robot_radius))
    if o6:
        c = config['controller_server']['ros__parameters']
        old = c['progress_checker']
        c['progress_checker'] = {'plugin': 'nav2_controller::PoseProgressChecker',
                                 'required_movement_radius': old['required_movement_radius'], 'required_movement_angle': 0.5,
                                 'movement_time_allowance': old['movement_time_allowance']}
        changes.append('progress_checker %s -> PoseProgressChecker(angle 0.5)' % old['plugin'])
        f = c['FollowPath']
        for key, value in (('use_rotate_to_heading', True), ('rotate_to_heading_min_angle', 0.785), ('allow_reversing', False)):
            changes.append('FollowPath.%s %r -> %r' % (key, f.get(key), value))
            f[key] = value
    return changes


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source')
    ap.add_argument('output')
    ap.add_argument('--robot-radius', type=float, default=None, help='생략하면 원본 반경 유지(A/B 단계). C 단계는 0.20')
    ap.add_argument('--o6', action='store_true')
    a = ap.parse_args(argv)
    raw = Path(a.source).read_bytes()
    config = yaml.safe_load(raw)
    changes = apply(config, a.robot_radius, a.o6)
    with open(a.output, 'x') as f:
        f.write('# 생성 파일(make_v1_sim_params.py). 원본 %s sha256 %s\n' % (Path(a.source).name, hashlib.sha256(raw).hexdigest()))
        for line in changes:
            f.write('# 변경: %s\n' % line)
        yaml.safe_dump(config, f, sort_keys=False, allow_unicode=True)
    print('\n'.join(changes))


if __name__ == '__main__':
    main()
