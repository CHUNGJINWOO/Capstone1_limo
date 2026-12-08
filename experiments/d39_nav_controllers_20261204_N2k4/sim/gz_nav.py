#!/usr/bin/env python3
"""[모의 전용] 격리 Gazebo 에서 저장 지도 자율주행(NAV) 스택 한 번: 제어기 설정만 바꿔 같은 장면을 돌리고 참값으로 잰다.

사용: gz_nav.py <실행 폴더> <장면> <nav2 yaml>
학습 메모
  * 속도 경로는 실차 NAV launch 그대로: controller → velocity_smoother → collision_monitor → rotation_escape → light_safety → /cmd_vel_locked.
    모의 구동은 /cmd_vel_locked → 0.2 s 시한 중계 → 회전 불감대 모의 → Gazebo. 실차와 무관하다.
  * 위치·간격은 Gazebo 참값이다. AMCL 은 쓰지 않으므로 '위치추정 실패/공분산 취소'는 이 시험에 없다.
  * 시험 도구가 Agent 대신 /safety/authority 를 10 Hz 로 낸다.
  * 데이터가 없으면 error 로 끝낸다(빈 기록을 성공으로 세지 않는다). 준비 실패는 INVALID 이며 성능에 넣지 않는다.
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
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes  # noqa: E402

OUT, SCENE, NAV2 = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
WORLD, SPAWN, GOAL, EVENT, LIMIT = scenes.SCENES[SCENE]
GZ = HERE.parents[1] / 'd28_light_onboard_20261202_L1a0/explore_fix_1203/gazebo'
HALF = (0.161, 0.11)                          # 실차 외형 절반(0.322 x 0.22 m)
STACK_LOG = ['stack']
CHAIN = ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_cm', '/cmd_vel_checked', '/cmd_vel_locked')


def start(cmd, name):
    return subprocess.Popen(cmd, stdout=(OUT / (name + '.log')).open('x'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def outline(segs):
    return np.concatenate([np.linspace(a, b, int(math.dist(a, b) / 0.005) + 2) for a, b in segs])


def gap(pose, pts):
    """차체 직사각형과 장애물 윤곽점 사이의 최소 간격(m). 0 = 겹침."""
    _, x, y, th = pose
    d = pts - [x, y]
    bx, by = d[:, 0] * math.cos(th) + d[:, 1] * math.sin(th), -d[:, 0] * math.sin(th) + d[:, 1] * math.cos(th)
    return float(np.hypot(np.maximum(np.abs(bx) - HALF[0], 0), np.maximum(np.abs(by) - HALF[1], 0)).min())


def cpu_seconds(pgid, key):
    """launch 프로세스 그룹 안에서 이름에 key 가 있는 프로세스의 누적 CPU 시간 s."""
    for d in Path('/proc').iterdir():
        if d.name.isdigit():
            try:
                if os.getpgid(int(d.name)) == pgid and key in (d / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='ignore'):
                    f = (d / 'stat').read_text().rsplit(')', 1)[1].split()
                    return (int(f[11]) + int(f[12])) / os.sysconf('SC_CLK_TCK')
            except (OSError, ProcessLookupError):
                pass
    return None


def ign(service, reqtype, req):
    p = subprocess.Popen(['ign', 'service', '-s', service, '--reqtype', reqtype, '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000',
                          '--req', req], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return p


def main():
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('IGN_PARTITION'), 'isolated sim only'
    rclpy.init()
    node = rclpy.create_node('d39_gz_nav')
    status, latches, poses, cmds, plans, depth_codes = {}, [], [], {k: [] for k in CHAIN}, [], []
    grids = {'global': None, 'local': None}
    map_odom = [None]

    def on_status(m):
        d = json.loads(m.data)
        if d.get('state') == 'LATCHED' and status.get('state') != 'LATCHED':
            latches.append({'t': time.time(), 'reasons': d.get('reasons')})
        status.update(d)

    chain = (OUT / 'chain.csv').open('x', buffering=1)

    def on_cmd(m, k):
        t = time.time()
        cmds[k].append((t, m.linear.x, m.angular.z))
        chain.write('%.3f,%s,%.3f,%.3f\n' % (t, k[1:], m.linear.x, m.angular.z))

    world_csv = (OUT / 'world.csv').open('x', buffering=1)

    def on_truth(m):
        t = time.time()
        if poses and t - poses[-1][0] < 0.05:
            return
        p = m.pose.pose.position
        poses.append((t, p.x, p.y, yaw(m.pose.pose.orientation)))
        world_csv.write('%.3f,%.4f,%.4f,%.4f\n' % poses[-1])

    node.create_subscription(String, '/safety/status', on_status, 10)
    for k in CHAIN:
        node.create_subscription(Twist, k, lambda m, k=k: on_cmd(m, k), 100)
    node.create_subscription(Odometry, '/ground_truth/world_odom', on_truth, 50)
    node.create_subscription(PathMsg, '/plan', lambda m: plans.append((time.time(), [(p.pose.position.x, p.pose.position.y) for p in m.poses])), 10)
    node.create_subscription(String, '/auto_mapping/depth_status', lambda m: depth_codes.append(json.loads(m.data).get('code')), 20)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: grids.__setitem__('global', m), qos)
    node.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: grids.__setitem__('local', m), qos)
    from tf2_msgs.msg import TFMessage

    def on_tf(m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                map_odom[0] = (t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation))

    node.create_subscription(TFMessage, '/tf', on_tf, 100)
    authority = node.create_publisher(Bool, '/safety/authority', 10)
    node.create_timer(0.1, lambda: authority.publish(Bool(data=True)))

    def spin(seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(node, timeout_sec=0.01)
        return until()

    def lethal_in(which, region):
        """비용지도에서 region(지도 좌표 사각형) 안의 치명(100) 칸 수. local 은 odom 좌표라 map->odom 으로 옮긴다. 자료 없으면 None."""
        g = grids[which]
        if g is None or (which == 'local' and map_odom[0] is None):
            return None
        a = np.asarray(g.data, np.int8).reshape(g.info.height, g.info.width)
        iy, ix = np.nonzero(a == 100)
        x = g.info.origin.position.x + (ix + 0.5) * g.info.resolution
        y = g.info.origin.position.y + (iy + 0.5) * g.info.resolution
        if which == 'local':
            tx, ty, th = map_odom[0]
            x, y = tx + x * math.cos(th) - y * math.sin(th), ty + x * math.sin(th) + y * math.cos(th)
        x0, y0, x1, y1 = region
        return int(((x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)).sum())

    res = {'scene': SCENE, 'nav2': NAV2.name, 'deadband': float(os.environ['D12_DEADBAND']), 'spawn': SPAWN, 'goal': [round(v, 3) for v in GOAL]}
    procs = {}
    try:
        procs['gazebo'] = start(['ros2', 'launch', str(GZ / 'gz_sensors.launch.py')], 'gazebo')
        if not spin(60, lambda: len(poses) > 5):
            res['error'] = 'NO_GROUND_TRUTH'
            return res
        procs['truth_tf'] = start([sys.executable, '-s', '-B', '-u', str(HERE / 'truth_tf.py')], 'truth_tf')
        procs['map'] = start(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args', '-p', 'yaml_filename:=%s' % (OUT / 'map.yaml'),
                              '-p', 'use_sim_time:=true'], 'map_server')
        procs['map_lc'] = start(['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args', '-r', '__node:=lifecycle_manager_map',
                                 '-p', 'autostart:=true', '-p', "node_names:=['map_server']", '-p', 'use_sim_time:=true'], 'map_lc')
        # 격리 환경에서 lifecycle change_state 응답이 유실되면 기동이 중단되거나(Aborting) 그대로 멈춘다(r1_align180_base, r1_remove_low_base;
        #  d28 gz_startup_1204 에도 기록). 그때만 스택 전체를 한 번 더 띄운다(설정·시험 내용 동일, 첫 로그 보존, 횟수는 결과에 남긴다).
        stack_cmd = ['ros2', 'launch', str(HERE / 'stack/launch/light_navigation.launch.py'), 'start_sensors:=false', 'camera:=true',
                     'nav2_params:=%s' % NAV2, 'use_sim_time:=true', 'publish_base_tf:=false', 'camera_x:=0.12', 'camera_z:=0.04',
                     'camera_pitch:=0.0', 'camera_roll:=0.0']
        for attempt in (0, 1):
            log_name = 'stack' if attempt == 0 else 'stack_retry'
            status.clear()
            procs['stack'] = start(stack_cmd, log_name)
            text = lambda: (OUT / (log_name + '.log')).read_text(errors='replace')
            ready = lambda: status.get('state') == 'NORMAL' and 'Managed nodes are active' in text()
            spin(55, lambda: ready() or 'Aborting bringup' in text())
            res['bringup_retries'] = attempt
            if ready():
                break
            if attempt == 0:
                stop(procs['stack'])
                spin(5)
        if not ready():
            res['error'] = 'NOT_READY:%s %s' % (status.get('state'), status.get('reasons'))
            return res
        STACK_LOG[0] = log_name
        spin(8, lambda: False)
        if status.get('state') != 'NORMAL':
            res['error'] = 'NOT_NORMAL_BEFORE_GOAL:%s %s' % (status.get('state'), status.get('reasons'))
            return res
        client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        if not client.wait_for_server(timeout_sec=20):
            res['error'] = 'NO_ACTION_SERVER'
            return res
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL[0], GOAL[1]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(GOAL[2] / 2), math.cos(GOAL[2] / 2)
        pgid = procs['stack'].pid
        cpu0 = cpu_seconds(pgid, '__node:=controller_server')
        t0 = time.time()
        sending = client.send_goal_async(goal)
        spin(15, sending.done)
        if not (sending.done() and sending.result().accepted):
            res['error'] = 'GOAL_REJECTED'
            return res
        done = sending.result().get_result_async()
        res['t0_epoch'] = round(t0, 3)
        box_pts, box_from, box_to, region = None, None, None, None
        clears = []
        end = time.monotonic() + LIMIT
        next_probe = 0.0
        while time.monotonic() < end and not done.done():
            spin(0.05)
            if EVENT and box_from is None and poses[-1][1] >= EVENT['at_x']:
                sx, sy, sz = EVENT['size']
                if EVENT['kind'] == 'ahead':
                    _, x, y, th = poses[-1]
                    d = EVENT['face'] + sx / 2
                    cx, cy = x + d * math.cos(th), y + d * math.sin(th)
                else:
                    (cx, cy), th = EVENT['center'], 0.0
                geom = '<geometry><box><size>%.3f %.3f %.3f</size></box></geometry>' % (sx, sy, sz)
                sdf = ('<sdf version="1.8"><model name="sudden"><static>true</static><pose>%.4f %.4f %.4f 0 0 %.5f</pose><link name="l">'
                       '<collision name="c">%s</collision><visual name="v">%s</visual></link></model></sdf>') % (cx, cy, sz / 2, th, geom, geom)
                p = ign('/world/sim_world/create', 'ignition.msgs.EntityFactory', 'sdf: "%s"' % sdf.replace('"', '\\"'))
                spin(6, lambda: p.poll() is not None)
                if 'true' not in p.communicate(timeout=3)[0]:
                    res['error'] = 'SPAWN_FAILED'
                    return res
                box_from = time.time()
                c, s = math.cos(th), math.sin(th)
                k = [(cx + a * c - b * s, cy + a * s + b * c) for a, b in
                     ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
                box_pts = outline([(k[i], k[(i + 1) % 4]) for i in range(4)])
                region = (cx - sx / 2 - 0.05, cy - sy / 2 + 0.05, cx + sx / 2 + 0.05, cy + sy / 2 - 0.05)     # 통로 벽 칸은 빼고 상자 둘레만
                res['box'] = {'center': [round(cx, 3), round(cy, 3)], 'spawn_at_s': round(box_from - t0, 1)}
                end = time.monotonic() + LIMIT                      # 사건 뒤부터 제한 시간
            if box_from and box_to is None and 'remove_after' in EVENT and time.time() - box_from >= EVENT['remove_after']:
                res['box']['marked_before_remove'] = {w: lethal_in(w, region) for w in grids}
                res['box']['pose_before_remove'] = [round(v, 3) for v in poses[-1][1:]]
                p = ign('/world/sim_world/remove', 'ignition.msgs.Entity', 'name: "sudden" type: MODEL')
                spin(6, lambda: p.poll() is not None)
                if 'true' not in p.communicate(timeout=3)[0]:
                    res['error'] = 'REMOVE_FAILED'
                    return res
                box_to = time.time()
                res['box']['removed_at_s'] = round(box_to - t0, 1)
            if box_to and time.monotonic() >= next_probe:
                next_probe = time.monotonic() + 0.5
                clears.append((round(time.time() - box_to, 1), lethal_in('global', region), lethal_in('local', region)))
        res['goal_status'] = done.result().status if done.done() else None           # 4 = SUCCEEDED, 6 = ABORTED, None = 시간 초과
        t1 = time.time()
        res['seconds'] = round(t1 - t0, 1)
        spin(1.0)
        cpu1 = cpu_seconds(pgid, '__node:=controller_server')
        if cpu0 is not None and cpu1 is not None:
            res['controller_cpu_percent'] = round(100 * (cpu1 - cpu0) / (t1 - t0 + 1.0), 1)
        part = [p for p in poses if t0 <= p[0] <= t1 + 1.0]
        if len(part) < 20 or not cmds['/cmd_vel_nav']:
            res['error'] = 'NO_DATA poses=%d nav_cmds=%d' % (len(part), len(cmds['/cmd_vel_nav']))
            return res
        last = part[-1]
        res['end_pos_err_m'] = round(math.dist(last[1:3], GOAL[:2]), 3)
        res['end_yaw_err_rad'] = round(abs(wrap(last[3] - GOAL[2])), 3)
        res['path_m'] = round(sum(math.dist(a[1:3], b[1:3]) for a, b in zip(part, part[1:])), 3)
        res['turn_rad'] = round(sum(abs(wrap(b[3] - a[3])) for a, b in zip(part, part[1:])), 2)
        world = outline(scenes.segments(WORLD))
        res['min_gap_world_m'] = round(min(gap(p, world) for p in part), 3)
        if box_pts is not None:
            on = [p for p in part if box_from <= p[0] <= (box_to or 1e18)]
            res['box']['min_gap_m'] = round(min(gap(p, box_pts) for p in on), 3) if on else None
            if box_to:
                moved = next((p for p in part if p[0] > box_to and math.dist(p[1:3], res['box']['pose_before_remove'][:2]) > 0.15), None)
                res['box']['moved_0p15m_after_remove_s'] = round(moved[0] - box_to, 1) if moved else None
                for i, w in ((1, 'global'), (2, 'local')):
                    seen = [c for c in clears if c[i] is not None]
                    zero = next((c[0] for c in seen if c[i] == 0), None)
                    res['box'][w + '_marks_cleared_after_s'] = zero if seen else 'NO_GRID'
                    res['box'][w + '_marks_last'] = seen[-1][i] if seen else None
                res['box']['clear_series'] = clears[:240]
        # 첫 전역 경로에서 벗어난 거리(추종 오차). 사건이 있는 장면은 재계획이 정상이므로 참고값.
        first = next((p for t, p in plans if t >= t0 and len(p) > 3), None)
        if first:
            path_pts = outline(list(zip(first, first[1:])))
            e = [float(np.hypot(*(path_pts - [p[1], p[2]]).T).min()) for p in part]
            res['xtrack_mean_m'], res['xtrack_max_m'] = round(float(np.mean(e)), 3), round(max(e), 3)
        # 0.1 s 격자로 '최종 출력 명령'과 '1 s 뒤 참값 변화'를 비교
        arr = np.array(part)
        out = cmds['/cmd_vel_locked']
        t_out = np.array([c[0] for c in out]) if out else np.zeros(0)
        stuck = weak = still = rot = 0.0
        for tk in np.arange(t0 + 0.5, t1 - 1.0, 0.1):
            i = int(np.searchsorted(t_out, tk)) - 1
            v, w = (out[i][1], out[i][2]) if i >= 0 and tk - out[i][0] < 0.3 else (0.0, 0.0)
            a, b = arr[min(np.searchsorted(arr[:, 0], tk), len(arr) - 1)], arr[min(np.searchsorted(arr[:, 0], tk + 1.0), len(arr) - 1)]
            moved = math.hypot(b[1] - a[1], b[2] - a[2]) > 0.01 or abs(wrap(b[3] - a[3])) > 0.03
            if not moved:
                still += 0.1
                if abs(v) > 0.01 or abs(w) > 0.01:
                    stuck += 0.1
            if abs(v) < 0.02 and abs(w) > 0.01:
                rot += 0.1
                if abs(w) < 0.2:
                    weak += 0.1
        res['no_motion_s'], res['commanded_but_no_motion_s'] = round(still, 1), round(stuck, 1)
        res['pure_rotation_s'], res['weak_rotation_lt0p2_s'] = round(rot, 1), round(weak, 1)
        nav = [c for c in cmds['/cmd_vel_nav'] if c[0] >= t0]
        res['first_pure_rotation_nav_wz'] = next((round(c[2], 3) for c in nav if abs(c[1]) < 0.02 and abs(c[2]) > 0.01), None)
        res['min_vx'] = {k[1:]: round(min((c[1] for c in v), default=0.0), 4) for k, v in cmds.items()}
        res['max_abs'] = {k[1:]: [round(max((c[1] for c in v), default=0.0), 3), round(max((abs(c[2]) for c in v), default=0.0), 3)] for k, v in cmds.items()}
        res['latches'] = [{'at_s': round(l['t'] - t0, 1), 'reasons': l['reasons']} for l in latches]
        res['depth_codes'] = {str(c): depth_codes.count(c) for c in set(depth_codes)}
        return res
    finally:
        for name in ('stack', 'map_lc', 'map', 'truth_tf', 'gazebo'):
            stop(procs.get(name))
        log = (OUT / (STACK_LOG[0] + '.log')).read_text(errors='replace') if (OUT / (STACK_LOG[0] + '.log')).exists() else ''
        res['log'] = {key: log.count(word) for key, word in (
            ('progress_failures', 'Failed to make progress'), ('plan_failures', 'failed to create plan'), ('spin', 'Running spin'),
            ('wait', 'Running wait'), ('backup', 'Running backup'), ('clear_costmap', 'Received request to clear entirely'),
            ('monitor_stops', 'Robot to stop due to'), ('escape_pass', '회전 탈출 통과'), ('collision_ahead', 'collision ahead'),
            ('no_valid_traj', 'No valid trajectories'), ('loop_missed', 'Control loop missed'), ('goal_failed', 'Goal failed'))}
        (OUT / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
        print(json.dumps({k: v for k, v in res.items() if k != 'box'}, ensure_ascii=False))
        if 'box' in res:
            print(json.dumps({k: v for k, v in res['box'].items() if k != 'clear_series'}, ensure_ascii=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
