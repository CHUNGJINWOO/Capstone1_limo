"""Central(노트북 역할, 기본 domain 192) 자율 주행 그래프: 기존 SLAM Toolbox · Nav2(기존 NavFn A*) · explore_lite 재사용. (claude-02, 2026-11-26)

무엇: Edge(Gazebo LIMO)의 /scan · /tf · /tf_static · /clock · /odom_nav2 를 Sim Link Bridge가 Central로 전달하면,
      이 launch가 지도 작성·경로 계획·프런티어 탐색을 Central에서 실행한다. 모든 속도 출력은 /central/cmd_vel 로만 나가고,
      Central Command Adapter → (브리지) → Edge Command Gate → 기존 Safety Gate → Gazebo 순서로만 바퀴에 닿는다.
재사용(무수정): slam_toolbox online_async_launch.py + limo_capstone/config/integrated_slam_params.yaml,
      nav2_bringup navigation_launch.py + integrated_nav2_lidar_only_slow_params.yaml(기존 Gazebo 웹 체인에서 쓰던 LiDAR 전용 프로파일;
      planner = nav2_navfn_planner, use_astar: true), explore_lite + integrated_explore_params.yaml.
      매개변수 파일은 수정하지 않고 use_sim_time·remap만 launch에서 덮어쓴다.
F4(LiDAR ICP odom)와 odom→base_footprint TF는 PHASE1 §2의 Phase 2 초기 배치대로 Edge에 둔다(Gate가 로컬 신선도 입력으로 쓰기 때문).
환경 변수: CENTRAL_SLAM=1(기본) · CENTRAL_NAV2=1 · CENTRAL_EXPLORE=0 — 단계별 시험을 위해 켜고 끈다.
안전: 이 그래프에는 /cmd_vel·/cmd_vel_raw·/fleet/nav_cmd_vel 발행자가 없다(브리지 egress 금지 목록과 같은 이유).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
import yaml


def _on(name, default):
    return os.environ.get(name, default) == '1'


def generate_launch_description():
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'isolated run only'
    assert os.environ.get('ROS_DOMAIN_ID') in [str(d) for d in range(191, 196)], 'approved domains 191-195 only'
    cap = get_package_share_directory('limo_capstone')
    cfg = os.path.join(cap, 'config')
    # integrated_nav2_lidar_only_slow_params.yaml은 설치 share에 없고 src에만 있다(기존 tests/web_mapping_isolated/stack.launch.py도
    # src 경로를 읽는다). 설치본에 있으면 설치본, 없으면 저장소 src를 읽기 전용으로 쓴다.
    src_cfg = os.path.realpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'capstone_ws', 'src', 'limo_capstone', 'config'))
    def conf(name):
        p = os.path.join(cfg, name)
        return p if os.path.exists(p) else os.path.join(src_cfg, name)
    out = []
    if _on('CENTRAL_SLAM', '1'):
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'use_sim_time': 'true', 'slam_params_file': conf('integrated_slam_params.yaml')}.items()))
    # "알고리즘 한계 ⊆ 안전 한계"(claude-01 회신, EP-R9 검토 전 임시): Edge는 vx<0, vx>0.15, |wz|>0.5를 잘라 받지 않고 거부한다.
    # 값이 정확히 같으면 부동소수 오차로 거부될 수 있으므로 마진을 둔다(vx 0~0.14, |wz|≤0.45). 이 프로파일에서만 덮어쓰고 공유 YAML은 그대로다.
    # 후진 금지 결과로 backup 복구는 실제로 움직이지 않는다(기존 Safety Gate D-01이 후진을 0으로 만드는 실차 체인과 같은 결과) → CP-G09.
    # RewrittenYaml은 목록 값(min/max_velocity)을 문자열로 남겨 실제로 적용되지 않았다(실행 중 get_parameters로 확인, 2026-11-26).
    # 그래서 공유 YAML을 읽어 이 프로파일 소유의 덮어쓰기만 반영한 병합 파일을 실행 폴더(ROS_LOG_DIR의 부모 = DS_OUT)에 남기고 그것을 쓴다.
    OVERRIDES = {('velocity_smoother', 'min_velocity'): [0.0, 0.0, -0.45], ('velocity_smoother', 'max_velocity'): [0.14, 0.0, 0.45],
                 ('behavior_server', 'max_rotational_vel'): 0.45}
    base = yaml.safe_load(open(conf('integrated_nav2_lidar_only_slow_params.yaml')))
    for (node, key), val in OVERRIDES.items():
        base[node]['ros__parameters'][key] = val
    run_dir = os.path.dirname(os.environ.get('ROS_LOG_DIR', '')) or os.getcwd()
    nav2_params = os.path.join(run_dir, 'nav2_params_effective_dist_sim.yaml')
    with open(nav2_params, 'w') as f:
        f.write('# 생성 파일(provenance): integrated_nav2_lidar_only_slow_params.yaml + 분산 sim 덮어쓰기 ' + repr(OVERRIDES) + '\n')
        yaml.safe_dump(base, f, sort_keys=False)
    if _on('CENTRAL_NAV2', '1'):
        out.append(GroupAction(actions=[
            # 기존 통합 launch는 이 두 출력을 /cmd_vel_raw(Gate 입력)로 보냈다. 분산 구성에서는 Central Adapter 입력으로 보낸다.
            SetRemap(src='cmd_vel_smoothed', dst='/central/cmd_vel'),
            # behavior_server(spin/backup/wait)는 기존에 smoother를 건너뛰었다. 분산 프로파일에서는 controller와 같은 smoother 입력으로
            # 보내 위 한계를 Nav2 안에서 일괄 적용한다(새 클램프 코드를 만들지 않고 기존 velocity_smoother를 재사용).
            SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_nav'),
            SetRemap(src='odom', dst='/odom_nav2'),
            SetRemap(src='/odom', dst='/odom_nav2'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
                launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                                  'params_file': nav2_params}.items()),
        ]))
    if _on('CENTRAL_EXPLORE', '0'):
        out.append(Node(package='explore_lite', executable='explore', name='explore_node', output='screen',
                        parameters=[conf('integrated_explore_params.yaml'), {'use_sim_time': True}]))
    return LaunchDescription(out)
