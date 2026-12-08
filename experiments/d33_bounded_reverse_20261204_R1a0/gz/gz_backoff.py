#!/usr/bin/env python3
"""[모의 전용] 격리 Gazebo: 주행 중 로봇 코앞에 상자를 놓아 정체를 만들고 d33 제한 후진이 무엇을 바꾸는지 잰다.

사용: gz_backoff.py <stack> <nav2 yaml> <실행 폴더> <모드: auto|off|stop> <상자 앞면까지 m>
  auto  allow_backoff + 막힘 감지   off  후진 없음(대조)   stop  auto 와 같되 후진 중 권한을 거둔다(정지 명령)
학습 메모
  * 위치·거리·겹침은 Gazebo 참값(/ground_truth/world_odom)으로 잰다. odom 보고값은 따로 적어 비교한다.
  * 시험 도구가 운영자로서 /safety/authority 를 10 Hz 로 낸다. 출력은 잠금 /cmd_vel_locked → 모의 구동. 실차와 무관하다.
  * 데이터가 없으면 error 로 끝낸다(빈 기록을 성공으로 세지 않는다).
"""
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from std_msgs.msg import Bool, String

STACK, NAV2, OUT, MODE, FACE = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4], float(sys.argv[5])
HERE = Path(__file__).resolve().parent
GZ = HERE.parents[1] / 'd28_light_onboard_20261202_L1a0/explore_fix_1203/gazebo'
sys.path.insert(0, str(STACK / 'tests'))
import mock_world as M  # noqa: E402

HALF = (0.161, 0.11)
BOX_DEPTH, BOX_WIDTH = 0.10, 0.30
SPAWN_AT_X, GOAL_MAP = 1.8, (3.0, 0.0)          # 참값 x 가 여기에 닿으면 상자를 놓는다. 목표는 지도 좌표(시작점 원점)


def start(cmd, name):
    return subprocess.Popen(cmd, stdout=(OUT / (name + '.log')).open('x'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def poses():
    out = []
    for r in (OUT / 'world.csv').read_text().split('\n')[:-1]:
        r = r.split(',')
        if r[1] == 'POSE':
            out.append((float(r[0]), float(r[2]), float(r[3]), float(r[4])))
    return out


def gap(pose, segments):
    """차체 직사각형과 선분들 사이의 최소 간격(m). 0 = 겹침."""
    _, x, y, th = pose
    pts = np.concatenate([np.linspace(a, b, int(math.dist(a, b) / 0.005) + 2) for a, b in segments]) - [x, y]
    bx, by = pts[:, 0] * math.cos(th) + pts[:, 1] * math.sin(th), -pts[:, 0] * math.sin(th) + pts[:, 1] * math.cos(th)
    return float(np.hypot(np.maximum(np.abs(bx) - HALF[0], 0), np.maximum(np.abs(by) - HALF[1], 0)).min())


def main():
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('IGN_PARTITION'), 'isolated sim only'
    rclpy.init()
    node = rclpy.create_node('d33_gz_backoff')
    status, reports, out_cmd, latches = {}, [], [], []
    grant = [True]

    def on_status(m):
        d = json.loads(m.data)
        if d.get('state') == 'LATCHED' and status.get('state') != 'LATCHED':
            latches.append({'t': time.time(), 'reasons': d.get('reasons')})
        status.update(d, t=time.monotonic())

    node.create_subscription(String, '/safety/status', on_status, 10)
    node.create_subscription(String, '/safety/backoff_report', lambda m: reports.append((time.time(), json.loads(m.data))), 10)
    chain = (OUT / 'chain.csv').open('x', buffering=1)
    for topic in ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_cm', '/cmd_vel_checked', '/cmd_vel_locked'):
        node.create_subscription(Twist, topic, lambda m, k=topic: chain.write('%.3f,%s,%.3f,%.3f\n' % (time.time(), k[1:], m.linear.x, m.angular.z)), 50)
    depth_codes = []
    node.create_subscription(String, '/auto_mapping/depth_status', lambda m: depth_codes.append(json.loads(m.data).get('code')), 20)
    node.create_subscription(Twist, '/cmd_vel_locked', lambda m: out_cmd.append((time.time(), m.linear.x, m.angular.z)), 100)
    authority = node.create_publisher(Bool, '/safety/authority', 10)
    if MODE.startswith('solo'):
        node.destroy_publisher(authority)                    # 단독 시험 도구가 유일한 권한 발행자여야 한다
    else:
        node.create_timer(0.1, lambda: authority.publish(Bool(data=grant[0])))

    def spin(seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(node, timeout_sec=0.02)
        return until()

    res = {'mode': MODE, 'box_face_m': FACE, 'nav2': NAV2.name}
    procs = {}
    try:
        procs['gazebo'] = start(['ros2', 'launch', str(GZ / 'gz_sensors.launch.py')], 'gazebo')
        procs['truth'] = start([sys.executable, '-s', '-u', str(GZ / 'truth_recorder.py'), str(STACK / 'tests'), str(OUT)], 'truth')
        if not spin(60, lambda: (OUT / 'world.csv').exists() and 'POSE' in (OUT / 'world.csv').read_text()):
            res['error'] = 'NO_GROUND_TRUTH'
            return res
        allow = 'false' if MODE == 'off' else 'true'
        procs['stack'] = start(['ros2', 'launch', str(STACK / 'launch/light_mapping.launch.py'), 'start_sensors:=false', 'camera:=true',
                                'icp:=true', 'nav2_params:=%s' % NAV2, 'use_sim_time:=true', 'publish_base_tf:=false', 'camera_x:=0.12',
                                'camera_z:=0.04', 'camera_pitch:=0.0', 'camera_roll:=0.0', 'allow_backoff:=' + allow, 'backoff_auto:=' + ('false' if MODE.startswith('solo') else allow)], 'stack')
        active = lambda: 'Managed nodes are active' in (OUT / 'stack.log').read_text(errors='replace')
        if not spin(90, lambda: status.get('state') == 'NORMAL' and active()):
            res['error'] = 'NOT_READY:%s %s' % (status.get('state'), status.get('reasons'))
            return res
        spin(8)
        if MODE.startswith('solo'):
            before = poses()[-1]
            tool = subprocess.Popen([sys.executable, '-s', '-u', str(HERE.parent / 'cand/deploy/backoff_solo.py'), str(OUT / 'solo.json'),],
                                    stdin=subprocess.PIPE, stdout=(OUT / 'solo.log').open('x'), stderr=subprocess.STDOUT, text=True)
            # 학습 메모: 사람의 키 입력을 흉내 낸다(yes → 전진 뒤 Enter → 후진 뒤 줄자 값은 비움). 각 입력은 질문이 나온 뒤에 보낸다.
            for question, line in (('전원 스위치', 'yes\n'), ('Enter = 후진 시작', '\n'), ('줄자로 잰', '\n')):
                if not spin(40, lambda: question in (OUT / 'solo.log').read_text(errors='replace') or tool.poll() is not None) or tool.poll() is not None:
                    break
                if question == 'Enter = 후진 시작':
                    res['truth_before_reverse'] = [round(v, 3) for v in poses()[-1][1:]]
                if question == '줄자로 잰':
                    res['truth_after_reverse'] = [round(v, 3) for v in poses()[-1][1:]]
                tool.stdin.write(line)
                tool.stdin.flush()
                if question == 'Enter = 후진 시작' and MODE == 'solostop':
                    if spin(15, lambda: (status.get('backoff') or {}).get('active')):
                        spin(1.0)
                        res['enter_at_epoch'] = time.time()
                        tool.stdin.write('\n')                      # 후진 중 사람의 Enter = 정지
                        tool.stdin.flush()
                        spin(1.5)
                        res['last_reverse_output_after_enter_s'] = round(max([t - res['enter_at_epoch'] for t, v, _ in out_cmd
                                                                              if t >= res['enter_at_epoch'] and v < -1e-4], default=0.0), 3)
            spin(15, lambda: tool.poll() is not None)
            res['tool_rc'] = tool.poll()
            res['truth_start'] = [round(v, 3) for v in before[1:]]
            res['solo'] = json.loads((OUT / 'solo.json').read_text()) if (OUT / 'solo.json').exists() else None
            if 'truth_before_reverse' in res and 'truth_after_reverse' in res:
                res['truth_reverse_m'] = round(math.dist(res['truth_before_reverse'][:2], res['truth_after_reverse'][:2]), 3)
            else:
                res['error'] = 'SOLO_INCOMPLETE'
            return res
        client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        if not client.wait_for_server(timeout_sec=20):
            res['error'] = 'NO_ACTION_SERVER'
            return res
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL_MAP
        goal.pose.pose.orientation.w = 1.0
        sending = client.send_goal_async(goal)
        spin(15, sending.done)
        if not (sending.done() and sending.result().accepted):
            res['error'] = 'GOAL_REJECTED'
            return res
        handle = sending.result()
        done = handle.get_result_async()
        if not spin(40, lambda: poses()[-1][1] >= SPAWN_AT_X):
            res['error'] = 'NEVER_REACHED_SPAWN_LINE %s' % (poses()[-1],)
            return res
        _, x, y, th = poses()[-1]
        d = FACE + BOX_DEPTH / 2
        cx, cy = x + d * math.cos(th), y + d * math.sin(th)
        geom = '<geometry><box><size>%.3f %.3f 0.6</size></box></geometry>' % (BOX_DEPTH, BOX_WIDTH)
        sdf = ('<sdf version="1.8"><model name="sudden"><static>true</static><pose>%.4f %.4f 0.3 0 0 %.5f</pose><link name="l">'
               '<collision name="c">%s</collision><visual name="v">%s</visual></link></model></sdf>') % (cx, cy, th, geom, geom)
        spawn = subprocess.Popen(['ign', 'service', '-s', '/world/sim_world/create', '--reqtype', 'ignition.msgs.EntityFactory',
                                  '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000', '--req', 'sdf: "%s"' % sdf.replace('"', '\\"')],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        spin(6, lambda: spawn.poll() is not None)
        text = spawn.communicate(timeout=3)[0]
        if 'true' not in text:
            res['error'] = 'SPAWN_FAILED ' + text[:200]
            return res
        t0 = time.time()
        res['t0_epoch'] = round(t0, 3)
        c, s = math.cos(th), math.sin(th)
        corner = lambda a, b: (cx + a * c - b * s, cy + a * s + b * c)
        k = [corner(-BOX_DEPTH / 2, -BOX_WIDTH / 2), corner(BOX_DEPTH / 2, -BOX_WIDTH / 2),
             corner(BOX_DEPTH / 2, BOX_WIDTH / 2), corner(-BOX_DEPTH / 2, BOX_WIDTH / 2)]
        box = [(k[i], k[(i + 1) % 4]) for i in range(4)]
        res['box_center'], res['robot_at_spawn'] = [round(cx, 3), round(cy, 3)], [round(x, 3), round(y, 3), round(th, 3)]
        spin(1.0)
        res['gap_to_box_1s_after_spawn_m'] = round(gap(poses()[-1], box), 3)
        stopped = None
        end = time.monotonic() + 110
        while time.monotonic() < end and not done.done():
            spin(0.05)
            if MODE == 'stop' and stopped is None and (status.get('backoff') or {}).get('active'):
                spin(1.0)                                   # 후진이 절반쯤 간 때에 정지 명령(권한 보류)
                grant[0] = False
                stopped = time.time()
                spin(6.0)
                break
        res['goal_status'] = done.result().status if done.done() else None       # 4 = SUCCEEDED
        res['seconds_after_spawn'] = round(time.time() - t0, 1)
        part = [p for p in poses() if p[0] >= t0]
        if len(part) < 20:
            res['error'] = 'TOO_FEW_POSES'
            return res
        world = list(M.SEGMENTS) + list(M.LOW)
        res['min_gap_box_m'] = round(min(gap(p, box) for p in part), 3)
        res['min_gap_world_m'] = round(min(gap(p, world) for p in part), 3)
        res['end_pose'] = [round(v, 3) for v in part[-1][1:]]
        res['end_dist_to_goal_m'] = round(math.hypot(part[-1][1] - (1.0 + GOAL_MAP[0]), part[-1][2] - (1.0 + GOAL_MAP[1])), 3)
        res['passed_box'] = bool(max((p[1] for p in part)) > cx + BOX_DEPTH / 2 + HALF[0])
        # 참값 후진: 출력이 음수였던 구간마다 시작 방향의 반대쪽 이동
        spans, cur = [], None
        for t, v, _ in out_cmd:
            if t < t0:
                continue
            if v < -0.01:
                cur = [t, t] if cur is None else [cur[0], t]
            elif cur is not None:
                spans.append(cur)
                cur = None
        if cur is not None:
            spans.append(cur)
        res['reverse'] = []
        for a, b in spans:
            seg = [p for p in part if a - 0.15 <= p[0] <= b + 0.6]
            if len(seg) >= 2:
                p0, p1 = seg[0], seg[-1]
                res['reverse'].append({'at_s': round(a - t0, 1), 'cmd_s': round(b - a, 2),
                                       'truth_m': round(-((p1[1] - p0[1]) * math.cos(p0[3]) + (p1[2] - p0[2]) * math.sin(p0[3])), 3),
                                       'truth_side_m': round(abs(-(p1[1] - p0[1]) * math.sin(p0[3]) + (p1[2] - p0[2]) * math.cos(p0[3])), 3),
                                       'gap_box_end_m': round(gap(p1, box), 3)})
        res['min_out_vx'] = round(min((v for _, v, _ in out_cmd), default=0), 4)
        res['reports'] = [dict(r, at_s=round(t - t0, 1)) for t, r in reports]
        res['depth_codes'] = {c: depth_codes.count(c) for c in set(depth_codes)}
        res['latches'] = [{'at_s': round(l['t'] - t0, 1), 'reasons': l['reasons']} for l in latches]
        if stopped is not None:
            after = [p for p in part if p[0] >= stopped]
            res['stop'] = {'at_s': round(stopped - t0, 1), 'truth_travel_after_stop_m': round(sum(math.dist(a[1:3], b[1:3]) for a, b in zip(after, after[1:])), 4),
                           'last_nonzero_output_after_stop_s': round(max([t - stopped for t, v, w in out_cmd if t >= stopped and (abs(v) > 1e-4 or abs(w) > 1e-4)], default=0.0), 3)}
        elif MODE == 'stop':
            res['error'] = 'NO_BACKOFF_TO_STOP'
        return res
    finally:
        for name in ('stack', 'truth', 'gazebo'):
            stop(procs.get(name))
        log = (OUT / 'stack.log').read_text(errors='replace') if (OUT / 'stack.log').exists() else ''
        for key, word in (('monitor_stops', 'Robot to stop due to'), ('progress_failures', 'Failed to make progress'),
                          ('nav_backup', 'Running backup'), ('nav_spin', 'Running spin'), ('escape_pass', '회전 탈출 통과'), ('backoff_asked', '후진 요청 결과')):
            res[key] = log.count(word)
        (OUT / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
        print(json.dumps(res, ensure_ascii=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
