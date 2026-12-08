"""d53 도구의 노트북 시험. 합성 bag(실제 rosbag2 형식)·가짜 명령만 쓴다. LIMO 에 접속하지 않는다.

실행:  source /opt/ros/humble/setup.bash && source capstone_ws/install/setup.bash && /usr/bin/python3 -B -m unittest -v test_d53

학습 메모: 검사기가 '통과시키지 말아야 할 것'(사후 명령, 행동 뒤에 누른 명령, 고장과 겹친 정지, 영상 없음, odom 공백)을
각각 만들어 넣고 거부되는지 본다. 합성 자료의 통과는 실차 수집이 된다는 증거가 아니다.
"""
import json
import math
import os
import stat
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'tools'))
import check_actions as chk  # noqa: E402
import cue  # noqa: E402

import rosbag2_py  # noqa: E402
from action_msgs.msg import GoalStatus, GoalStatusArray  # noqa: E402
from limo_msgs.msg import LimoStatus  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rcl_interfaces.msg import Log  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

T0, OFF = 1_800_000_000.0, 5.0          # 노트북 시각 기준, LIMO 시계는 5 s 앞선다


def make_bag(folder, dur, v=lambda t: 0.0, w=lambda t: 0.0, video=True, success_at=None, fault_at=None, odom_hole=None, latched=False):
    wr = rosbag2_py.SequentialWriter()
    wr.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = {'/odom': 'nav_msgs/msg/Odometry', '/safety/status': 'std_msgs/msg/String', '/limo_status': 'limo_msgs/msg/LimoStatus',
              '/rec/rgb/compressed': 'sensor_msgs/msg/CompressedImage', '/rosout': 'rcl_interfaces/msg/Log',
              '/navigate_to_pose/_action/status': 'action_msgs/msg/GoalStatusArray', '/auto_mapping/depth_status': 'std_msgs/msg/String'}
    for n, t in topics.items():
        wr.create_topic(rosbag2_py.TopicMetadata(name=n, type=t, serialization_format='cdr'))
    put = lambda n, m, t: wr.write(n, serialize_message(m), int((T0 + OFF + t) * 1e9))
    x = y = yaw = 0.0
    for i in range(int(dur * 50) + 1):
        t = i / 50
        yaw += w(t) / 50
        x += v(t) * math.cos(yaw) / 50
        y += v(t) * math.sin(yaw) / 50
        if not (odom_hole and odom_hole[0] <= t <= odom_hole[1]):
            m = Odometry()
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.twist.twist.linear.x, m.twist.twist.angular.z = float(v(t)), float(w(t))
            put('/odom', m, t)
        if i % 5 == 0:
            put('/safety/status', String(data=json.dumps({'state': 'LATCHED' if latched else 'NORMAL', 'reason': '', 'motor_output': 'ARMED', 'estop': False,
                                                          'latched': latched, 'stall_suspect': False})), t)
        if i % 25 == 0:
            put('/auto_mapping/depth_status', String(data=json.dumps({'state': 'ready', 'code': 'DEPTH_READY'})), t)
            put('/limo_status', LimoStatus(control_mode=1, battery_voltage=11.5, error_code=0), t)
        if video and i % 10 == 0:
            put('/rec/rgb/compressed', CompressedImage(format='jpeg'), t)
        if i % 50 == 0:
            s = GoalStatus(status=4 if success_at is not None and t >= success_at else 2)
            s.goal_info.goal_id.uuid[0] = 7
            put('/navigate_to_pose/_action/status', GoalStatusArray(status_list=[s]), t)
        if fault_at is not None and i == int(fault_at * 50):
            put('/rosout', Log(level=40, name='limo_base', msg='UART/MCU fault: bounded zero attempt, motion inhibited until restart; reason=x'), t)
    del wr
    return folder


class Checker(unittest.TestCase):
    def run_case(self, script, mode='nav', **bag):
        """script = [(구간 안 시각 s, 입력 줄)]"""
        d = Path(tempfile.mkdtemp(prefix='d53t_'))
        now = [T0]
        s = cue.Session(d / 's', mode, 'devval', 'H107', clock=lambda: now[0], echo=lambda *_: None)
        for t, line in script:
            now[0] = T0 + t
            s.handle(line)
        (d / 'clock.jsonl').write_text(json.dumps({'laptop_epoch': T0, 'offset_s': OFF, 'uncertainty_s': 0.003}) + '\n')
        make_bag(d / 'bag', **bag)
        total, rows = chk.run(d / 's' / 'cues.jsonl', d / 'clock.jsonl', [d / 'bag'], None, d / 'out')
        return total, rows[0]

    STOP = [(0, 'e command_stop'), (6.0, 'c stop 멈춰'), (11, 's command_stop'), (12, 'd ok')]

    def test_live_stop_while_moving(self):
        total, r = self.run_case(self.STOP, dur=16, v=lambda t: 0.2 if 1 < t < 6.5 else 0.0)
        self.assertEqual(r['quality'], 'PASS', r)
        self.assertEqual(total['stop_supervision_candidates'], 1)
        self.assertAlmostEqual(r['stop_commands'][0]['stop_latency_s'], 0.5, delta=0.05)
        self.assertTrue(total['bag_integrity_ok'])

    def test_cue_after_action_is_not_supervision(self):
        _, r = self.run_case(self.STOP, dur=16, v=lambda t: 0.2 if 1 < t < 4.0 else 0.0)
        self.assertEqual(r['quality'], 'FAIL')
        self.assertFalse(r['stop_commands'][0]['supervision_candidate'])
        self.assertIn('이미 정지', r['stop_commands'][0]['why'])

    def test_posthoc_never_becomes_command(self):
        _, r = self.run_case([(0, 'e command_stop'), (11, 's command_stop'), (11.5, 'x 2 사실은 멈추라고 말했다'), (12, 'd ok')],
                             dur=16, v=lambda t: 0.2 if 1 < t < 6.5 else 0.0)
        self.assertEqual(r['stop_commands'], [])
        self.assertEqual(r['declared_causes'][0]['verdict'], 'contradicts')
        self.assertEqual(len(r['posthoc']), 1)

    def test_fault_with_stop_is_separated(self):
        total, r = self.run_case(self.STOP, dur=16, v=lambda t: 0.2 if 1 < t < 6.5 else 0.0, fault_at=6.2)
        self.assertEqual(total['stop_supervision_candidates'], 0)
        self.assertIn('uart_or_link_fault', r['flags'])

    def test_gate_latch_matters_only_in_nav(self):
        bag = dict(dur=16, v=lambda t: 0.2 if 1 < t < 6.5 else 0.0, latched=True)
        total, r = self.run_case(self.STOP, mode='rc', **bag)
        self.assertEqual((total['stop_supervision_candidates'], r['quality']), (1, 'PASS'), r)
        self.assertIn('gate_latched_not_actuating', r['flags'])
        total, _ = self.run_case(self.STOP, mode='nav', **bag)
        self.assertEqual(total['stop_supervision_candidates'], 0)

    def test_normal_labels_and_external_video(self):
        v = lambda t: 0.2 if 1 < t < 6.5 else 0.0
        total, r = self.run_case(self.STOP, dur=16, v=v)
        self.assertEqual((r['stop_evidence'], total['normal_stop_labels'], total['normal_stop_labels_with_external_video']), ('odom_only', 1, 0))
        self.assertIn('odom_only', r['flags'])
        self.assertEqual(r['commands'][0]['robot_input'], 'see_web_record')
        self.assertEqual(r['evidence']['depth_status']['states'], ['ready:DEPTH_READY'])
        total, r = self.run_case([self.STOP[0], (0.5, 'v 삼각대 휴대폰, 바퀴와 바닥 테이프')] + self.STOP[1:], mode='rc', dur=16, v=v)
        self.assertEqual((r['stop_evidence'], total['normal_stop_labels_with_external_video']), ('odom+external_video_declared', 1))
        self.assertEqual(r['commands'][0]['robot_input'], 'not_recorded')

    def test_fault_or_latch_never_normal_label(self):
        script = [(0, 'e goal_stop'), (11, 's goal_arrival'), (12, 'd ok')]
        for bad in ({'fault_at': 7.0}, {'latched': True}):
            total, r = self.run_case(script, dur=16, v=lambda t: 0.2 if 1 < t < 7 else 0.0, success_at=7.5, **bad)
            self.assertEqual((total['normal_stop_labels'], r['declared_causes'][0]['verdict']), (0, 'mixed_with_fault'), bad)

    def test_not_stopping(self):
        _, r = self.run_case(self.STOP, dur=16, v=lambda t: 0.2 if t > 1 else 0.0)
        self.assertEqual(r['stop_commands'][0]['verdict'], 'not_stopped')
        self.assertEqual(r['quality'], 'FAIL')

    def test_odom_hole_is_unverifiable(self):
        _, r = self.run_case(self.STOP, dur=16, v=lambda t: 0.2 if 1 < t < 6.5 else 0.0, odom_hole=(6.4, 15.5))
        self.assertEqual(r['stop_commands'][0]['verdict'], 'unverifiable')
        self.assertEqual(r['quality'], 'FAIL')

    def test_goal_arrival(self):
        script = [(0, 'e goal_stop'), (0.5, 'c goal 문 앞으로 가 | goal=1.5,0.0,0 target=door'), (11, 's goal_arrival'), (12, 'd ok')]
        _, r = self.run_case(script, dur=16, v=lambda t: 0.2 if 1 < t < 7 else 0.0, success_at=7.5)
        self.assertEqual(r['quality'], 'PASS', r)
        self.assertEqual(r['commands'][0]['meta']['target'], 'door')
        _, r = self.run_case(script, dur=16, v=lambda t: 0.2 if 1 < t < 7 else 0.0)
        self.assertEqual(r['declared_causes'][0]['verdict'], 'contradicts')

    def test_no_video_fails(self):
        _, r = self.run_case(self.STOP, dur=16, v=lambda t: 0.2 if 1 < t < 6.5 else 0.0, video=False)
        self.assertEqual(r['quality'], 'FAIL')
        self.assertTrue(any('영상' in m for m in r['missing']))

    def test_rotate_hold_and_history(self):
        _, r = self.run_case([(0, 'e rotate'), (10, 'd ok')], mode='rc', dur=14, w=lambda t: 0.4 if 1 < t < 7 else 0.0)
        self.assertTrue(r['behavior_done'], r)
        self.assertIn('rc_inputs_not_recorded', r['flags'])
        _, r = self.run_case([(0, 'e hold'), (9, 's hold'), (10, 'd ok')], mode='rc', dur=14)
        self.assertTrue(r['behavior_done'])
        self.assertEqual(r['history_selection'][0]['keyframes'], 1)           # 정지 구간은 거리 선택으로 1장만 남는다
        self.assertTrue(r['history_selection'][0]['needs_time_samples'])
        self.assertEqual(r['quality'], 'PASS', r)

    def test_rc_safety_stop_unverifiable(self):
        _, r = self.run_case([(0, 'e obstacle_stop'), (9, 's obstacle_safety'), (10, 'd ok')], mode='rc', dur=14,
                             v=lambda t: 0.2 if 1 < t < 6 else 0.0)
        self.assertEqual(r['declared_causes'][0]['verdict'], 'unverifiable')
        self.assertEqual(r['quality'], 'REVIEW')

    def test_refuses_without_clock_and_existing_out(self):
        d = Path(tempfile.mkdtemp(prefix='d53t_'))
        (d / 'clock.jsonl').write_text('')
        (d / 'c.jsonl').write_text(json.dumps({'type': 'session', 'seq': 1}) + '\n')
        with self.assertRaises(chk.Refuse):
            chk.run(d / 'c.jsonl', d / 'clock.jsonl', [d], None, d / 'out')
        with self.assertRaises(chk.Refuse):
            chk.run(d / 'c.jsonl', d / 'clock.jsonl', [d], None, d)


class Cue(unittest.TestCase):
    def make(self, d, purpose='devval', place='H107', mode='rc', **kw):
        return cue.Session(d, mode, purpose, place, echo=lambda *_: None, **kw)

    def test_rules(self):
        d = tempfile.mkdtemp(prefix='d53t_')
        with self.assertRaises(cue.Reject):
            self.make(d + '/f', purpose='final', place='H107')
        self.make(d + '/a')
        with self.assertRaises(cue.Reject):
            self.make(d + '/a', purpose='train')                       # 한 폴더에 목적 혼합 금지
        s = self.make(d + '/b')
        for bad in ('c stop 멈춰', 'e ramp', 'e same_scene', 'e nothing'):
            with self.assertRaises(cue.Reject, msg=bad):
                s.handle(bad)
        self.make(d + '/r', ramp='현장 확인 근거').handle('e ramp')

    def test_prepared_time_and_resume(self):
        d = tempfile.mkdtemp(prefix='d53t_')
        now = [100.0]
        s = self.make(d, clock=lambda: now[0])
        s.handle('e command_stop')
        s.handle('p stop 멈춰')
        now[0] = 142.0
        s.handle('')
        rows = [json.loads(x) for x in Path(d, 'cues.jsonl').read_text().splitlines()]
        self.assertEqual((rows[-1]['type'], rows[-1]['laptop_epoch'], rows[-1]['text']), ('command', 142.0, '멈춰'))
        s2 = self.make(d, clock=lambda: now[0])
        rows = [json.loads(x) for x in Path(d, 'cues.jsonl').read_text().splitlines()]
        self.assertEqual(rows[-1]['result'], 'interrupted')
        s2.handle('e straight')
        self.assertEqual(s2.episode, 'E02')
        self.assertEqual([r['seq'] for r in rows], list(range(1, len(rows) + 1)))


class FieldScript(unittest.TestCase):
    """manual_rec.sh 를 가짜 ros2·중계·기록기로 돌려 관문 판정만 본다."""

    def setUp(self):
        self.d = Path(tempfile.mkdtemp(prefix='d53t_'))
        (self.d / 'app').mkdir()
        (self.d / 'rec').mkdir()
        (self.d / 'bin').mkdir()
        src = HERE.parent / 'field'
        for n in ('manual_rec.sh', 'topics_manual.txt', 'nav_bag.sh', 'topics_nav_d53.txt', 'settle.sh'):
            (self.d / 'app' / n).write_text((src / n).read_text())

    def prepare(self, locked=True, relay_grows=True):
        out = '/cmd_vel_locked' if locked else '/cmd_vel'
        ros2 = self.d / 'bin' / 'ros2'
        ros2.write_text('#!/bin/sh\necho "String value is: %s"\n' % out)
        ros2.chmod(ros2.stat().st_mode | stat.S_IEXEC)
        (self.d / 'app' / 'record_relay.py').write_text(
            'import time\nn=0\nwhile True:\n    n+=%d\n    print(\'record {"pairs": %%d}\' %% max(n,1), flush=True)\n    time.sleep(0.2)\n'
            % (1 if relay_grows else 0))
        (self.d / 'rec' / 'record_field.sh').write_text(
            'mkdir -p "$1/bag"; trap \'echo meta > "$1/bag/metadata.yaml"; exit 0\' INT TERM\n'
            'while :; do echo xxxxxxxx >> "$1/bag/bag_0.db3"; sleep 0.2; done\n')

    def sh(self, *args):
        env = dict(os.environ, REC_ROOT=str(self.d / 'rec'), NO_SOURCE='1', GATE_GAP_S='1', GATE_FIRST_S='1', MIN_FREE_GB='1',
                   PATH=str(self.d / 'bin') + ':' + os.environ['PATH'])
        return subprocess.run(['bash', str(self.d / 'app' / 'manual_rec.sh'), *args], env=env, capture_output=True, text=True, timeout=90)

    def test_go_then_stop(self):
        self.prepare()
        r = self.sh('start', 't1')
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(self.sh('check', 't1').returncode, 0)
        r = self.sh('stop', 't1')
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertNotEqual(self.sh('check', 't1').returncode, 0)

    def test_refuses_unlocked(self):
        self.prepare(locked=False)
        r = self.sh('start', 't2')
        self.assertEqual(r.returncode, 5, r.stderr)
        self.assertEqual(list((self.d / 'rec' / 'out').iterdir()), [])

    def test_nogo_without_pairs(self):
        self.prepare(relay_grows=False)
        r = self.sh('start', 't3')
        self.sh('stop', 't3')
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn('쌍 증가 없음', r.stderr)

    def test_topics_never_include_cmd_vel(self):
        read = lambda p: [x for x in p.read_text().split('\n') if x and x[0] != '#']
        for n in ('topics_manual.txt', 'topics_nav_d53.txt'):
            names = read(HERE.parent / 'field' / n)
            self.assertNotIn('/cmd_vel', names)
            self.assertIn('/auto_mapping/depth_status', names)
            self.assertEqual(len(names), len(set(names)))
        base = read(HERE.parents[1] / 'd41_localization_compare_20261205_L3q8' / 'field' / 'topics_navloc.txt')
        self.assertEqual(read(HERE.parent / 'field' / 'topics_nav_d53.txt'), base + ['/auto_mapping/depth_status'])

    def settle(self, safety, depth):
        ros2 = self.d / 'bin' / 'ros2'
        ros2.write_text('#!/bin/sh\ncase "$*" in *safety/status*) echo \'%s\' ;; *depth_status*) echo \'%s\' ;; esac\n' % (safety, depth))
        ros2.chmod(ros2.stat().st_mode | stat.S_IEXEC)
        env = dict(os.environ, REC_ROOT=str(self.d / 'rec'), NO_SOURCE='1', SETTLE_S='0', PATH=str(self.d / 'bin') + ':' + os.environ['PATH'])
        return subprocess.run(['bash', str(self.d / 'app' / 'settle.sh'), 's1'], env=env, capture_output=True, text=True, timeout=30).returncode

    def test_settle_verdicts(self):
        ok = '{"state": "NORMAL", "latched": false}'
        self.assertEqual(self.settle(ok, '{"state": "ready"}'), 0)
        self.assertEqual(self.settle('{"state": "LATCHED", "latched": true}', '{"state": "ready"}'), 6)
        self.assertEqual(self.settle(ok, '{"state": "error"}'), 6)
        self.assertEqual(self.settle(ok, ''), 1)

    def test_nav_bag_starts_and_uses_session_names(self):
        self.prepare()
        env = dict(os.environ, REC_ROOT=str(self.d / 'rec'), NO_SOURCE='1', START_WAIT_S='1')
        r = subprocess.run(['bash', str(self.d / 'app' / 'nav_bag.sh'), 'start', 'n1'], env=env, capture_output=True, text=True, timeout=30)
        pid = int((self.d / 'rec' / 'bag.pid').read_text())
        try:
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            again = subprocess.run(['bash', str(self.d / 'app' / 'nav_bag.sh'), 'start', 'n1'], env=env, capture_output=True, text=True, timeout=30)
            self.assertEqual(again.returncode, 4)
        finally:
            os.killpg(pid, 2)                                       # session.sh bag stop 과 같은 INT(프로세스 그룹)
        for _ in range(50):
            if list((self.d / 'rec' / 'out').glob('n1_bag_*/bag/metadata.yaml')):
                break
            time.sleep(0.1)
        self.assertTrue(list((self.d / 'rec' / 'out').glob('n1_bag_*/bag/metadata.yaml')))


if __name__ == '__main__':
    unittest.main()
