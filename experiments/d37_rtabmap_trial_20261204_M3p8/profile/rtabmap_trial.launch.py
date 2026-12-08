"""[d37 후보, 2026-12-04] RTAB-Map 별도 시험 프로파일(수동 이동 맵핑). 실차 미검증. 기존 SLAM Toolbox 구성은 바꾸지 않는다.

구성: YDLidar + URDF + DaBai RGB-D(컬러 켬) + limo_base(odom/IMU, 명령 발행자 없음) + EKF 입력 관문 + EKF(odom TF 유일)
      + 최종 안전 노드(잠금 출력) + [rtabmap:=true 일 때] rgbd_sync + rtabmap(map TF 유일, 새 DB)
제외: SLAM Toolbox, Frontier, AMCL, Nav2, 마커 검출, 웹, RMF. 이 런치는 어떤 속도 명령도 만들지 않는다.

필수 인자  bundle:=<성공 배포 묶음 폴더>(EKF·관문·카메라 런치를 읽기만 한다)
           db:=<아직 없는 .db 경로>  (rtabmap:=true 일 때)
rtabmap:=false  센서·TF·EKF 만 띄운다(LIMO 에 RTAB-Map 이 없을 때: 기록해서 노트북에서 오프라인 처리)

학습 메모
  * TF 발행자는 구간마다 하나: map→odom = rtabmap, odom→base_footprint = EKF, 그 아래는 이 런치의 정적 TF 와 URDF.
  * 카메라 드라이버는 publish_tf=False 라 optical 프레임 TF 를 여기서 낸다. 컬러/깊이 렌즈 간 좌우 어긋남은 실측 전이라 0.
  * '-d'(기존 DB 삭제) 인자를 쓰지 않는다. 같은 경로의 DB 가 있으면 시작하지 않는다.
  * 매개변수는 공식 humble-devel 의 turtlebot3_rgbd_scan 예제를 바탕으로 했다. odom 은 기존 EKF 를 쓴다(rtabmap_odom 없음).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch.substitutions import LaunchConfiguration
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

# RTAB-Map 내부 매개변수는 문자열이어야 한다.
RTAB = {'Reg/Strategy': '1', 'Reg/Force3DoF': 'true', 'RGBD/NeighborLinkRefining': 'true',
        'Grid/3D': 'false', 'Grid/RayTracing': 'true', 'Grid/RangeMin': '0.2', 'Grid/RangeMax': '3',
        'Grid/NormalsSegmentation': 'false', 'Grid/MaxGroundHeight': '0.05', 'Grid/MaxObstacleHeight': '0.4',
        'Grid/Sensor': '2',                        # 지도 = LiDAR + 카메라
        'Rtabmap/DetectionRate': '1', 'Mem/STMSize': '30'}
RGB, DEPTH, INFO = '/camera/color/image_raw', '/camera/depth/image_raw', '/camera/color/camera_info'


def setup(context):
    g = lambda k: LaunchConfiguration(k).perform(context)
    flag = lambda k: g(k) == 'true'
    bundle = os.path.abspath(g('bundle'))
    need = {'ekf_gate': os.path.join(bundle, 'localization', 'ekf_gate', 'ekf_input_gate_node.py'),
            'ekf_params': os.path.join(bundle, 'localization', 'config', 'ekf_light.yaml'),
            'camera': os.path.join(bundle, 'perception', 'launch', 'astra_light.launch.py'),
            'safety': os.path.join(bundle, 'safety', 'light_safety_node.py')}
    missing = [p for p in need.values() if not os.path.isfile(p)]
    if missing:
        raise RuntimeError('bundle 에 필요한 파일이 없습니다: ' + ', '.join(missing))
    sim = flag('use_sim_time')
    use_sim = {'use_sim_time': sim}
    tf = lambda name, args: Node(package='tf2_ros', executable='static_transform_publisher', name=name, arguments=args, parameters=[use_sim])
    a = []
    if flag('hardware'):
        a += [tf('static_tf_base_footprint_to_base_link', ['--z', g('base_footprint_z'), '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
              tf('static_tf_base_to_camera', ['--x', g('camera_x'), '--z', g('camera_z'), '--roll', g('camera_roll'), '--pitch', g('camera_pitch'),
                                              '--frame-id', 'base_link', '--child-frame-id', 'camera_link'])]
        for child in ('camera_color_optical_frame', 'camera_depth_optical_frame'):
            a.append(tf('static_tf_' + child, ['--roll', '-1.5707963', '--yaw', '-1.5707963', '--frame-id', 'camera_link', '--child-frame-id', child]))
        base_launch = os.path.join(share('limo_base'), 'launch', 'limo_base.launch.py')
        with open(base_launch, encoding='utf-8') as handle:
            if 'guarded_motion' not in handle.read():
                raise RuntimeError('설치된 limo_base 에 guarded_motion 이 없습니다(배포 묶음의 base overlay 를 source): ' + base_launch)
        a += [IncludeLaunchDescription(Src(os.path.join(share('ydlidar_ros2_driver'), 'launch', 'ydlidar.launch.py'))),
              IncludeLaunchDescription(Src(os.path.join(share('limo_description'), 'launch', 'load_urdf.launch.py'))),
              IncludeLaunchDescription(Src(need['camera']), launch_arguments={'rgb': 'true', 'depth_fps': g('depth_fps')}.items()),
              IncludeLaunchDescription(Src(base_launch), launch_arguments={'pub_odom_tf': 'false', 'guarded_motion': 'true', 'port_name': g('port_name')}.items())]
    a += [ExecuteProcess(cmd=['python3', '-s', '-B', need['ekf_gate'], '--ros-args', '-p', 'use_sim_time:=' + g('use_sim_time')], output='screen'),
          Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', parameters=[need['ekf_params'], use_sim]),
          # 출력은 잠금 토픽뿐. 이 프로파일에는 모터 출력 선택지가 없다.
          ExecuteProcess(cmd=['python3', '-s', '-u', need['safety'], '--ros-args', '-p', 'output_topic:=/cmd_vel_locked', '-p', 'allow_motor_drive:=false',
                              '-p', "required:=['scan','odom']", '-p', 'use_sim_time:=' + g('use_sim_time')], output='screen')]
    if not flag('rtabmap'):
        return a + [LogInfo(msg='RTABMAP_TRIAL sensors+EKF only (rtabmap:=false)')]
    db = g('db')
    if not db.endswith('.db'):
        raise RuntimeError('db:=<새 파일.db> 가 필요합니다')
    db = os.path.abspath(db)
    if os.path.exists(db):
        raise RuntimeError('이미 있는 DB 는 열지 않습니다(덮어쓰기 방지): ' + db)
    if not os.path.isdir(os.path.dirname(db)):
        raise RuntimeError('DB 폴더가 없습니다: ' + os.path.dirname(db))
    try:
        share('rtabmap_slam'), share('rtabmap_sync')
    except PackageNotFoundError as exc:
        raise RuntimeError('RTAB-Map 패키지가 없습니다(%s). 설치는 별도 승인. 지금은 rtabmap:=false 로 기록만 하세요' % exc)
    remap = [('rgb/image', RGB), ('depth/image', DEPTH), ('rgb/camera_info', INFO)]
    sync = {'approx_sync': True, 'approx_sync_max_interval': 0.02, 'qos': 2, 'qos_camera_info': 2, 'use_sim_time': sim}
    main = dict(RTAB, **{'frame_id': 'base_footprint', 'map_frame_id': 'map', 'subscribe_depth': False, 'subscribe_rgb': False,
                         'subscribe_rgbd': True, 'subscribe_scan': True, 'approx_sync': True, 'qos_scan': 2, 'qos_odom': 2,
                         'publish_tf': True, 'database_path': db, 'use_sim_time': sim})
    a += [Node(package='rtabmap_sync', executable='rgbd_sync', name='rgbd_sync', namespace='rtabmap', output='screen', parameters=[sync], remappings=remap),
          Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap', output='screen', parameters=[main],
               remappings=[('scan', '/scan'), ('odom', '/odometry/filtered')]),
          LogInfo(msg='RTABMAP_TRIAL db=%s' % db)]
    return a


def generate_launch_description():
    defaults = (('bundle', ''), ('db', ''), ('rtabmap', 'true'), ('hardware', 'true'), ('use_sim_time', 'false'), ('depth_fps', '15'),
                ('port_name', 'ttylimo'), ('base_footprint_z', '0.16'), ('camera_x', '0.084'), ('camera_z', '0.032'),
                ('camera_roll', '0.002'), ('camera_pitch', '0.044'))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults] + [OpaqueFunction(function=setup)])
