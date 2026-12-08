"""D1 환경 차이 조사용 최소 launch: 실제 Gate 하나(+선택: 오래 사는 보조 프로세스 N개)를 ExecuteProcess로 띄운다. 제품 launch가 아니다.
사용: ros2 launch mini_gate.launch.py gate:=<goal_gate_node.py 경로> dir:=<시도 폴더> [prefix:='strace …'] [extra:=0]
보조 프로세스(extra)는 SIGINT 뒤 0.4 s 동안 끝나지 않는 sleep 스크립트다 — launch가 '아직 살아 있는 자식'에게 두 번째 SIGINT를 보내는 시점을 늦추는지 본다.
"""
import shlex

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def build(context):
    gate = LaunchConfiguration('gate').perform(context)
    d = LaunchConfiguration('dir').perform(context)
    prefix = shlex.split(LaunchConfiguration('prefix').perform(context))
    extra = int(LaunchConfiguration('extra').perform(context))
    cmd = prefix + ['python3', '-s', '-B', gate, '--ros-args', '-p', 'use_sim_time:=false', '-p', 'safety_profile:=mock',
                    '-p', 'map_mode:=live', '-p', 'log_path:=%s/gate_log.jsonl' % d, '-p', 'save_dir:=%s/maps' % d]
    acts = [ExecuteProcess(cmd=cmd, output='screen')]
    slow = "import signal,time\nsignal.signal(signal.SIGINT, lambda *a: (time.sleep(0.4), exit(0)))\ntime.sleep(3600)"
    for _ in range(extra):
        acts.append(ExecuteProcess(cmd=['python3', '-I', '-c', slow], output='screen'))
    return acts


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('gate'), DeclareLaunchArgument('dir'),
                              DeclareLaunchArgument('prefix', default_value=''), DeclareLaunchArgument('extra', default_value='0'),
                              OpaqueFunction(function=build)])
