"""[V3 2026-11-29] Central 프로세스 종료 정책(candidate/launch/lifecycle_policy.py) 시험.

1) 분류 표(ROS 없음).
2) 결함 주입: 실제 launch 관리자(LaunchService)로 **가짜 프로세스**(이름 토큰만 실제와 같고 ROS·DDS를 쓰지 않는 sleep)를 띄운 뒤
   하나를 SIGKILL하고, 어떤 프로세스가 같이 종료되는지 본다. 전용 이름공간(D5_ISOLATED=1, unshare -rnmpf)에서만 돌린다.
   ROS 환경(launch 패키지)이 필요하다: source /opt/ros/humble/setup.bash.
실행: D5_ISOLATED=1 python3 -s -B tests/test_lifecycle_policy.py
"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'candidate/launch'))
import lifecycle_policy as LP                                    # noqa: E402

NAV = '/opt/ros/humble/lib/nav2_%s/%s'
CASES = {
    # 주행 묶음
    ('python3', '-s', '-B', '/x/candidate/gate/goal_gate_node.py', '--ros-args'): 'drive',
    ('python3', '-s', '-B', '/x/candidate/gate/watchdog_bridge.py'): 'drive',
    (NAV % ('controller', 'controller_server'), '--ros-args'): 'drive',
    (NAV % ('planner', 'planner_server'),): 'drive',
    (NAV % ('behaviors', 'behavior_server'),): 'drive',
    (NAV % ('bt_navigator', 'bt_navigator'),): 'drive',
    (NAV % ('velocity_smoother', 'velocity_smoother'),): 'drive',
    (NAV % ('smoother', 'smoother_server'),): 'drive',
    (NAV % ('waypoint_follower', 'waypoint_follower'),): 'drive',
    ('/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager', '--ros-args', '-r', '__node:=lifecycle_manager_navigation'): 'drive',
    ('/opt/ros/humble/lib/explore_lite/explore', '--ros-args'): 'drive',
    ('/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager', '--ros-args'): 'drive',     # 이름 모름 → 닫히는 쪽
    # 주행 전제
    ('python3', '-s', '-B', '/x/candidate/central/central_ingress.py', '--mode', 'm'): 'prereq',
    ('python3', '-s', '-B', '/x/candidate/edge_link/central_local.py', '--ipc', 's'): 'prereq',
    ('/x/build/tf_audit', '--ros-args'): 'prereq',
    ('/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node', '--ros-args'): 'prereq',
    ('/opt/ros/humble/lib/nav2_amcl/amcl', '--ros-args'): 'prereq',
    ('/opt/ros/humble/lib/nav2_map_server/map_server', '--ros-args'): 'prereq',
    ('/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager', '--ros-args', '-r', '__node:=d3_lifecycle'): 'prereq',
    # 그 밖(다른 프로세스를 닫지 않음)
    ('python3', '-s', '-B', '/x/candidate/central/depth_delivery.py'): 'other',
    ('/x/build_edge/install/limo_depth_codec/lib/limo_depth_codec/depth_codec', '--ros-args'): 'other',
    ('python3', '-s', '-B', '/x/candidate/central/map_checkpoint_node.py'): 'other',
    ('python3', '-s', '-B', '/x/candidate/central/obstacle_memory_node_v3.py'): 'other',
    ('python3', '-s', '-B', '/x/candidate/central/replay_feed.py', 'bag'): 'other',
}


class Classify(unittest.TestCase):
    def test_table(self):
        for cmd, want in CASES.items():
            self.assertEqual(LP.classify(cmd), want, cmd)

    def test_p1_frontier_by_configured_path(self):
        exe = '/x/p1/fleet_frontier_candidates'
        self.assertEqual(LP.classify((exe, '--ros-args'), exe), 'drive')
        self.assertEqual(LP.classify((exe, '--ros-args')), 'other')       # 설정과 다른 경로면 이름으로 판단하지 않는다

    def test_decision(self):
        self.assertTrue(LP.should_stop_drive('drive'))
        self.assertTrue(LP.should_stop_drive('prereq'))
        self.assertFalse(LP.should_stop_drive('other'))

    def test_launch_files_no_longer_close_the_whole_graph(self):
        d5 = (ROOT / 'candidate/launch/d5_central.launch.py').read_text()
        d3 = (ROOT / 'candidate/central/central_replay.launch.py').read_text()
        self.assertNotIn('EmitEvent(event=Shutdown(', d5)
        self.assertIn("'guard_policy': 'none'", d5)
        self.assertIn('lifecycle_policy.handlers(', d5)
        self.assertIn("if get('guard_policy') == 'none':", d3)
        self.assertIn("'guard_policy': 'graph'", d3)                   # 단독 D3 재생은 기존 동작 유지


# 실제 ROS 노드는 rclpy·rclcpp가 SIGINT 처리기를 설치한다. 시험 실행 사슬(timeout·unshare)은 SIGINT를 무시 상태로 물려주므로
# (2026-11-29 u2에서 확인: SigIgn에 SIGINT) 가짜 프로세스도 실제 노드처럼 기본 처리기로 되돌린다.
FAKE = textwrap.dedent('''
    import os, signal, sys, time
    signal.signal(signal.SIGINT, signal.default_int_handler)
    open(sys.argv[1], 'w').write(str(os.getpid()))
    time.sleep(120)
''')

RUNNER = textwrap.dedent('''
    import sys
    sys.path.insert(0, sys.argv[1])
    import lifecycle_policy as LP
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess
    fake, work, names = sys.argv[2], sys.argv[3], sys.argv[4:]
    procs = [ExecuteProcess(cmd=[sys.executable, '-I', fake, '%s/%d.pid' % (work, i), n], output='log') for i, n in enumerate(names)]
    ls = LaunchService(noninteractive=True)
    ls.include_launch_description(LaunchDescription(LP.handlers() + procs))
    sys.exit(ls.run())
''')

# 이름 토큰은 실제 명령의 마지막 경로 부분과 같다(분류기는 토큰의 basename을 본다).
GRAPH = ['/x/gate/goal_gate_node.py', '/opt/x/controller_server', '/opt/x/bt_navigator', '/x/gate/watchdog_bridge.py',
         '/x/central/central_ingress.py', '/opt/x/async_slam_toolbox_node', '/x/build/tf_audit', '/x/edge_link/central_local.py',
         '/x/central/depth_delivery.py', '/x/central/map_checkpoint_node.py']
DRIVE = {0, 1, 2, 3}


@unittest.skipUnless(os.environ.get('D5_ISOLATED') == '1', '전용 이름공간에서만')
class Inject(unittest.TestCase):
    def run_case(self, kill_index):
        work = Path(tempfile.mkdtemp(prefix='lp-'))
        (work / 'fake.py').write_text(FAKE)
        (work / 'runner.py').write_text(RUNNER)
        ls = subprocess.Popen([sys.executable, '-s', '-B', str(work / 'runner.py'), str(ROOT / 'candidate/launch'), str(work / 'fake.py'),
                               str(work)] + GRAPH, stdout=(work / 'launch.log').open('w'), stderr=subprocess.STDOUT)
        try:
            deadline = time.time() + 20
            while time.time() < deadline and len(list(work.glob('*.pid'))) < len(GRAPH):
                time.sleep(0.1)
            pids = {i: int((work / ('%d.pid' % i)).read_text()) for i in range(len(GRAPH))}
            os.kill(pids[kill_index], signal.SIGKILL)
            time.sleep(4.0)                                   # launch의 SIGINT → SIGTERM 단계 여유
            alive = {i for i, p in pids.items() if os.path.exists('/proc/%d' % p) and
                     open('/proc/%d/stat' % p).read().split(') ')[1][0] != 'Z'}
            return alive, (work / 'launch.log').read_text()
        finally:
            ls.send_signal(signal.SIGINT)
            try:
                ls.wait(15)
            except subprocess.TimeoutExpired:
                ls.kill()

    def test_other_process_death_closes_nothing(self):
        for idx in (8, 9):                                    # depth_delivery, map_checkpoint
            alive, log = self.run_case(idx)
            self.assertEqual(alive, set(range(len(GRAPH))) - {idx}, log[-1500:])

    def test_drive_member_death_closes_drive_group_only(self):
        for idx in (0, 1):                                    # 게이트, controller_server
            alive, log = self.run_case(idx)
            self.assertEqual(alive, set(range(len(GRAPH))) - DRIVE, log[-1500:])
            self.assertIn('주행 묶음 종료', log)

    def test_prerequisite_death_closes_drive_group_but_keeps_mapping(self):
        for idx in (4, 6, 7):                                 # ingress, tf_audit, central_local
            alive, log = self.run_case(idx)
            self.assertEqual(alive, set(range(len(GRAPH))) - DRIVE - {idx}, log[-1500:])
            self.assertIn(5, alive)                           # SLAM은 남는다(지도 유지)
        alive, log = self.run_case(5)                         # SLAM 자체가 죽으면 주행만 같이 닫힌다
        self.assertEqual(alive, set(range(len(GRAPH))) - DRIVE - {5}, log[-1500:])


if __name__ == '__main__':
    unittest.main(verbosity=2)
