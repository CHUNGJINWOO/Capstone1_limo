"""[v2: 필터 노드 OPENBLAS_NUM_THREADS=1, 미전송·미실행] Depth 필터 포함 잠금 시험 launch (Base·Gate·Watchdog·Nav2·SLAM 없음, 속도 명령 경로 없음).

기존 구성을 그대로 재사용한다:
 - Astra: 기존 `astra_depth_locked.launch.py`와 같은 resolve_depth 후보 프로파일(light_15 + RGB/UVC/XYZRGB off, depth 640x400@15)
 - 필터: `resolve_depth()`가 돌려주는 plan['filter'] 파라미터 그대로(processing_hz 4, point_stride 4, latest_frame_policy,
   data_timeout_sec = 1.25 — 실차 통합 launch와 동일). 설치본 `limo_depth_obstacles` 필터 노드를 그대로 쓴다(수정 없음).
 - TF: 통합 launch와 같은 정적 TF(base_footprint→base_link, base_link→camera_link)와 URDF(robot_state_publisher). 값은 통합 launch의
   기본값(카메라 x 0.084, z 0.03 — **CAD 참고값, 미검증**)이다. READY를 만들려고 TF를 조작하는 노드는 없다.
 - 같은 launch 안의 모든 노드가 launch 프로세스의 환경을 상속한다 → `run_profile.sh shm`으로 launch를 실행하면 Astra와 필터가
   같은 시험용 Fast DDS XML(16 MiB SHM)을 받는다(환경변수는 이 자식 프로세스 그룹에만 적용).
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from limo_capstone.real_depth_profile import resolve_depth

CAMERA_MOUNT = dict(x='0.084', y='0.0', z='0.03', roll='0.0', pitch='0.0', yaw='0.0')  # 통합 launch 기본값(CAD 참고, 미검증)


def static_tf(name, parent, child, x='0', y='0', z='0', roll='0', pitch='0', yaw='0'):
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name, output='screen',
                arguments=['--x', x, '--y', y, '--z', z, '--roll', roll, '--pitch', pitch, '--yaw', yaw,
                           '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    plan = resolve_depth(
        get_package_share_directory('astra_camera') + '/params/dabai_params.yaml',
        '/home/ROBOT_USER/astra_candidate_Q8v3_20261126/profile_candidate/profiles_candidate_NOT_DEPLOYED.yaml',
        'light_15', 'latest', '1.25', False,
    )
    assert plan['filter']['data_timeout_sec'] == 1.25 and plan['filter']['latest_frame_policy'] is True
    components = [ComposableNode(package='astra_camera', plugin=plugin, name=name,
                                 namespace='camera', parameters=[plan['camera']] if name == 'camera' else [])
                  for name, plugin in plan['components'].items()]
    desc = get_package_share_directory('limo_description')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(desc + '/launch/load_urdf.launch.py')),
        static_tf('static_tf_base_footprint_to_base_link', 'base_footprint', 'base_link', z='0.0'),
        static_tf('static_tf_base_to_camera', 'base_link', 'camera_link', **{
            'x': CAMERA_MOUNT['x'], 'y': CAMERA_MOUNT['y'], 'z': CAMERA_MOUNT['z'],
            'roll': CAMERA_MOUNT['roll'], 'pitch': CAMERA_MOUNT['pitch'], 'yaw': CAMERA_MOUNT['yaw']}),
        ComposableNodeContainer(name='astra_depth_locked_container', namespace='', package='rclcpp_components',
                                executable='component_container', composable_node_descriptions=components, output='screen'),
        Node(package='limo_depth_obstacles', executable='depth_obstacle_filter_node', name='depth_obstacle_filter',
             output='screen', parameters=[plan['filter']],
             # [v2] OpenBLAS 스레드 스핀 방지: 이 프로세스에만 적용(코드·설치본 무수정). 근거: depth_filter_profile/ 합성 재현(16스레드 6.7코어 → 1스레드 0.1코어)
             additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}),
    ])
