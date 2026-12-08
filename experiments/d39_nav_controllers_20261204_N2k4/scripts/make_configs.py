#!/usr/bin/env python3
"""12-02/03 배포 Nav2 설정(원본은 읽기만)에서 제어기 비교 후보를 '정확한 치환'으로 만든다.

학습 메모
  * 설정 파일을 손으로 고치면 무엇이 달라졌는지 잃는다. 치환 하나마다 원문이 정확히 한 번 있어야 하며, 아니면 실패한다.
  * RPP 개선(rppA)은 새 설계가 아니라 d28/explore_fix_1203 후보 A 의 세 변경을 그대로 쓴다.
      ① max_angular_accel 2.5→6.0 : Humble 1.1.20 rotateToHeading 은 각속도를 '측정 각속도 ± accel*dt' 로 자른다.
         정지 상태의 첫 명령 = accel / controller_frequency(15 Hz): 2.5→0.167, 6.0→0.40 rad/s. 상한 0.45 는 그대로.
      ② SimpleProgressChecker→PoseProgressChecker(0.5 rad 회전도 진행)   ③ 복구 BT 에서 BackUp 제거(후진 금지 유지)
  * shim·dwb 는 ②③을 rppA 와 똑같이 두고 제어기 블록(FollowPath)만 바꾼다. 그래야 차이가 '제어기'의 차이가 된다.
  * 속도 상한(0.14 m/s, 0.45 rad/s), robot_radius, inflation, costmap, collision_monitor, velocity_smoother 는 건드리지 않는다.
    마지막의 assert 가 controller_server·bt_navigator 밖이 원본과 같은지 검사한다.
사용: make_configs.py            (config/sim 과 config/limo 에 없는 파일만 만든다. 이미 있으면 내용이 같은지 확인)
"""
from pathlib import Path

import yaml

D = Path(__file__).resolve().parents[1]
D28 = D.parent / 'd28_light_onboard_20261202_L1a0'
BASES = {'nav': D28 / 'deploy/dist/nav_1202_2115/config/nav2_light_nav.yaml',             # 저장 지도 자율주행(실차 사용)
         'map': D28 / 'deploy/dist/afternoon_1202_1530/config/nav2_light_rot_1202.yaml'}  # 자동 맵핑(실차 사용)
# BT 경로는 yaml 에 절대경로로 적어야 한다. limo 값은 현장에서 만들 새 폴더(배포 묶음 밖)다.
BT_DIRS = {'sim': D / 'config/bt', 'limo': Path('/home/ROBOT_USER/limo_clean_1202/d39_nav_ctrl_1205/bt')}

SHIM = """    FollowPath:
      # [후보 shim] Rotation Shim(1.1.20) 이 경로 방향이 크게 다르면 먼저 제자리 회전하고, 그 밖에는 RPP 에 넘긴다.
      #  shim 은 회전 전에 footprint 충돌 검사(simulate_ahead_time)를 한다. closed_loop:false 는 측정 각속도가 아니라
      #  직전 '명령'에서 가속을 쌓는다(바퀴가 안 돌아도 명령이 0.40→0.45 로 커진다).
      #  주의: rotate_to_heading_angular_vel·max_angular_accel 은 같은 이름공간이라 shim 과 RPP 가 함께 읽는다.
      plugin: nav2_rotation_shim_controller::RotationShimController
      primary_controller: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
      angular_dist_threshold: 0.6
      angular_disengage_threshold: 0.3
      forward_sampling_distance: 0.4
      simulate_ahead_time: 1.0
      rotate_to_goal_heading: true
      closed_loop: false
"""

DWB = """    FollowPath:
      # [후보 dwb] 속도·가속 상한은 velocity_smoother 와 같게(0.14, 0.45, 0.5, 1.5). 후진 금지: min_vel_x 0.0.
      #  min_speed_xy·min_speed_theta: '거의 안 움직이면서 0.3 rad/s 보다 약한 회전' 표본을 버린다(회전 불감대 대책).
      #  StandardTrajectoryGenerator 는 속도 창을 acc*sim_time 으로 잡으므로(1.1.20) 정지에서도 0.45 까지 고를 수 있다.
      plugin: dwb_core::DWBLocalPlanner
      debug_trajectory_details: false
      min_vel_x: 0.0
      min_vel_y: 0.0
      max_vel_x: 0.14
      max_vel_y: 0.0
      max_vel_theta: 0.45
      min_speed_xy: 0.04
      max_speed_xy: 0.14
      min_speed_theta: 0.3
      acc_lim_x: 0.5
      acc_lim_y: 0.0
      acc_lim_theta: 1.5
      decel_lim_x: -0.5
      decel_lim_y: 0.0
      decel_lim_theta: -1.5
      vx_samples: 12
      vy_samples: 1
      vtheta_samples: 20
      sim_time: 2.0
      linear_granularity: 0.025
      angular_granularity: 0.025
      transform_tolerance: 0.5
      xy_goal_tolerance: 0.12
      trans_stopped_velocity: 0.05
      short_circuit_trajectory_evaluation: true
      stateful: true
      critics: [RotateToGoal, Oscillation, BaseObstacle, GoalAlign, PathAlign, PathDist, GoalDist]
      BaseObstacle.scale: 0.02
      PathAlign.scale: 32.0
      PathAlign.forward_point_distance: 0.1
      GoalAlign.scale: 24.0
      GoalAlign.forward_point_distance: 0.1
      PathDist.scale: 32.0
      GoalDist.scale: 24.0
      RotateToGoal.scale: 32.0
      RotateToGoal.slowing_factor: 5.0
      RotateToGoal.lookahead_time: -1.0
"""


def sub(text, old, new, count=1):
    assert text.count(old) == count, (old, text.count(old))
    return text.replace(old, new)


def common(text, bt):
    """후보 A 의 ②③: 진행 판정 교체와 후진 없는 BT."""
    i, j = text.index('    progress_checker:\n'), text.index('    general_goal_checker:\n')
    block = sub(text[i:j], 'nav2_controller::SimpleProgressChecker', 'nav2_controller::PoseProgressChecker')
    block = sub(block, 'required_movement_radius:', 'required_movement_angle: 0.5\n      required_movement_radius:')
    text = text[:i] + block + text[j:]
    lines = [ln for ln in text.split('\n') if 'default_nav_to_pose_bt_xml:' in ln and not ln.lstrip().startswith('#')]
    assert len(lines) == 1
    pad = lines[0][:len(lines[0]) - len(lines[0].lstrip())]
    return sub(text, lines[0], '%sdefault_nav_to_pose_bt_xml: %s\n%sdefault_nav_through_poses_bt_xml: %s'
               % (pad, bt / 'navigate_to_pose_no_backup.xml', pad, bt / 'navigate_through_poses_no_backup.xml'))


def controller(text, kind):
    if kind == 'rppA':
        return sub(text, 'max_angular_accel: 2.5', 'max_angular_accel: 6.0')
    i = text.index('    FollowPath:\n      plugin: nav2_regulated_pure_pursuit_controller')
    j = text.index('planner_server:\n')
    old = text[i:j]
    if kind == 'shim':
        params = sub(old, '    FollowPath:\n      plugin: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController\n', '')
        params = sub(params, 'max_angular_accel: 2.5', 'max_angular_accel: 6.0')
        return text[:i] + SHIM + params + text[j:]
    assert kind == 'dwb'
    return text[:i] + DWB + text[j:]


def check(base, new):
    """바뀐 곳이 허용된 범위 안인지: controller_server 와 bt_navigator 의 BT 경로만."""
    a, b = yaml.safe_load(base), yaml.safe_load(new)
    for k in a:
        if k == 'bt_navigator':
            x, y = dict(a[k]['ros__parameters']), dict(b[k]['ros__parameters'])
            for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
                x.pop(key, None), y.pop(key, None)
            assert x == y, k
        elif k != 'controller_server':
            assert a[k] == b[k], k
    assert set(a) == set(b)
    f = b['controller_server']['ros__parameters']['FollowPath']
    assert f.get('allow_reversing', False) is False and f.get('min_vel_x', 0.0) == 0.0
    assert f.get('max_vel_x', f.get('desired_linear_vel')) <= 0.14 and f.get('max_vel_theta', f.get('rotate_to_heading_angular_vel')) <= 0.45


def write(path, text):
    if path.exists():
        assert path.read_text() == text, '이미 있는 파일과 내용이 다르다(덮어쓰지 않음): %s' % path
    else:
        path.write_text(text)
        print('만듦', path.relative_to(D))


for mode, src in BASES.items():
    base = src.read_text()
    for where, bt in BT_DIRS.items():
        out = D / 'config' / where
        write(out / ('nav2_%s_base.yaml' % mode), base)
        for kind in ('rppA', 'shim', 'dwb'):
            head = '# [d39 2026-12-04 후보 %s] 원본 %s 에서 scripts/make_configs.py 로 생성. 실차 미검증.\n' % (kind, src.name)
            text = head + common(controller(base, kind), bt)
            check(base, text)
            write(out / ('nav2_%s_%s.yaml' % (mode, kind)), text)
