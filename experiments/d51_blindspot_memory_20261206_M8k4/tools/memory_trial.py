#!/usr/bin/env python3
"""[d51] 낮은 장애물이 시야에서 사라질 때 '기존 구현'이 위험 정보를 유지·해제하는지 보는 격리 합성 시험.

구성(모두 기존 것을 그대로 실행)
  * Nav2 Humble nav2_costmap_2d (노트북 1.1.20) + 12-02 배포 설정의 local_costmap 깊이 층
  * 12-05 배포본의 깊이 계산부 light_depth.core.Projector (clear_range_step 0.1, clear_height_step 0.025)
  * 기억 노드: d5 obstacle_memory_node_v3.py (11-13 설계의 최신 사본, 수정 없이 실행)
새로 만든 것은 '합성 세상'(평평한 바닥 + 직육면체)과 기록뿐이다.

학습 메모
  * 깊이 영상은 화면 광선과 바닥·상자의 교점으로 만든다. 잡음·결측·반사가 없는 이상적인 센서다. 실제 감지 성능이 아니다.
  * 로봇은 지정한 속도로 x 축을 따라 옮겨질 뿐 제어 루프가 없다(정지 명령에 반응하지 않는다). 따라서 '멈췄는가'가
    아니라 '그 시점에 정지 구역에 점이 있었는가'를 센다.
  * 격리: ROS_DOMAIN_ID 를 따로 쓰고 ROS_LOCALHOST_ONLY=1. LIMO 와 연결하지 않는다.
  * 사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B memory_trial.py <새 출력 폴더>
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
import yaml

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
DIST = ROOT / 'experiments/d28_light_onboard_20261202_L1a0/deploy/dist/nav_1202_2115'
MEMORY_NODE = ROOT / 'experiments/d5_integ_v3_20261129_S7c1/candidate/central/obstacle_memory_node_v3.py'
DOMAIN = '187'
sys.path.insert(0, str(DIST / 'perception'))
from light_depth.core import Projector, Settings  # noqa: E402

# 기록의 /tf_static 값(12-05 b10 회차)
TF = [('base_footprint', 'base_link', (0.0, 0.0, 0.16), (0.0, 0.0, 0.0, 1.0)),
      ('base_link', 'camera_link', (0.084, 0.0, 0.032), (0.0009997578431341827, 0.021998214377168, -2.199822170990906e-05, 0.999757509881546)),
      ('camera_link', 'camera_color_frame', (-0.0006230997443199158, 0.029931398391723634, 0.0002612617611885071),
       (-0.004222020972520113, -0.006176116410642862, -0.001948293298482895, 0.9999701380729675)),
      ('camera_color_frame', 'camera_color_optical_frame', (0.0, 0.0, 0.0), (-0.5, 0.5, -0.5, 0.5)),
      ('base_link', 'laser_link', (0.103, 0.0, -0.034), (0.0, 0.0, 0.0, 1.0))]
K = [454.83, 0.0, 330.6, 0.0, 454.83, 242.05, 0.0, 0.0, 1.0]
W, H = 640, 400
ZONE = (0.0, 0.40, 0.18)           # PolygonStop x0, x1, |y|
SPEED = 0.14
FRONT_FACE = 1.5                   # 상자 앞면의 세상 x


def quat_matrix(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def camera_chain():
    T = np.eye(4)
    for _parent, child, t, q in TF[:4]:
        M = np.eye(4)
        M[:3, :3], M[:3, 3] = quat_matrix(q), t
        T = T @ M
    return T


class Camera:
    """배포 Projector 를 그대로 쓰기 위한 합성 깊이 영상."""

    def __init__(self):
        T = camera_chain()
        q = matrix_quat(T[:3, :3])
        tr = type('T', (), {})()
        tr.translation = type('V', (), dict(zip('xyz', T[:3, 3])))()
        tr.rotation = type('Q', (), dict(zip('xyzw', q)))()
        s = Settings(clear_range_step=0.1, clear_height_step=0.025)
        self.projector = Projector(K, W, H, tr, s)
        self.stride = s.stride
        self.rays = self.projector.body.astype(float).reshape(len(range(0, H, s.stride)), len(range(0, W, s.stride)), 3)
        self.origin = T[:3, 3]

    def render(self, boxes):
        """boxes: 로봇 좌표의 (xmin, xmax, ymin, ymax, height)."""
        d, o = self.rays, self.origin
        with np.errstate(divide='ignore', invalid='ignore'):
            depth = np.where(d[..., 2] < -1e-6, -o[2] / d[..., 2], np.inf)
            for x0, x1, y0, y1, h in boxes:
                lo, hi = np.array([x0, y0, 0.0]), np.array([x1, y1, h])
                t0, t1 = (lo - o) / d, (hi - o) / d
                near, far = np.nanmax(np.minimum(t0, t1), axis=-1), np.nanmin(np.maximum(t0, t1), axis=-1)
                hit = (near <= far) & (near > 0) & (near < depth)
                depth = np.where(hit, near, depth)
        full = np.zeros((H, W), np.float32)
        full[::self.stride, ::self.stride] = np.where(np.isfinite(depth), depth, 0.0)
        return full


def laser(boxes, angles):
    out = np.full(len(angles), np.inf)
    d = np.stack([np.cos(angles), np.sin(angles)], 1)
    o = np.array([0.103, 0.0])
    for x0, x1, y0, y1, h in boxes:
        if h <= 0.126:
            continue
        with np.errstate(divide='ignore', invalid='ignore'):
            t0, t1 = (np.array([x0, y0]) - o) / d, (np.array([x1, y1]) - o) / d
            near, far = np.nanmax(np.minimum(t0, t1), 1), np.nanmin(np.maximum(t0, t1), 1)
        hit = (near <= far) & (near > 0)
        out = np.where(hit, np.minimum(out, near), out)
    return out


def costmap_params():
    d = yaml.safe_load((DIST / 'config/nav2_light_nav.yaml').read_text())
    p = d['local_costmap']['local_costmap']['ros__parameters']
    p['use_sim_time'] = False
    p['plugins'] = ['depth_low_layer', 'depth_high_layer', 'inflation_layer']     # LiDAR 층은 자기 층만 지우므로 뺀다
    p.pop('scan_layer', None)
    p['publish_frequency'] = 5.0
    return {'costmap': {'costmap': {'ros__parameters': p}}}


# 장면: (이름, 설명, 상자 높이, 계획)  계획: [(지속 s, 로봇 속도, 상자 있음)]
def scenarios():
    approach = (FRONT_FACE - 0.33) / SPEED
    return [
        ('approach_30', '3 cm 상자에 접근해 앞면 0.33 m 에서 대기', 0.03, 0.0, [(approach, SPEED, True), (4, 0, True)], {}),
        ('approach_50', '5 cm 상자 접근·대기', 0.05, 0.0, [(approach, SPEED, True), (4, 0, True)], {}),
        ('approach_100', '10 cm 상자 접근·대기', 0.10, 0.0, [(approach, SPEED, True), (4, 0, True)], {}),
        ('start_blind_50', '처음부터 앞면 0.33 m 에 있는 5 cm 상자', 0.05, FRONT_FACE - 0.33, [(6, 0, True)], {}),
        ('removed_in_view_50', '정지 상태(앞면 0.8 m)에서 보이던 5 cm 상자가 사라짐', 0.05, FRONT_FACE - 0.8, [(4, 0, True), (8, 0, False)], {}),
        ('removed_in_blind_50', '접근 뒤 사각에 들어간 5 cm 상자가 사라지고, 뒤로 옮겨 다시 봄', 0.05, 0.0,
         [(approach, SPEED, True), (2, 0, True), (5, 0, False), (0.6 / SPEED, -SPEED, False), (4, 0, False)], {}),
        ('cleared_in_blind_50', '접근 뒤 사각에 들어간 상태(상자는 그대로)에서 비용지도 전체 지우기 서비스를 호출', 0.05, 0.0,
         [(approach, SPEED, True), (2, 0, True), (6, 0, True)], {'clear_before_phase': 2}),
        ('drift_50', '5 cm 접근, 보고 odom 에 거리 5% 과대·방위 3 deg/m 오차', 0.05, 0.0, [(approach, SPEED, True), (4, 0, True)], {'scale': 1.05, 'yaw_per_m': math.radians(3)}),
    ]


def proc_usage(pid):
    try:
        f = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        rss = int(next(l.split()[1] for l in Path(f'/proc/{pid}/status').read_text().splitlines() if l.startswith('VmRSS')))
        return (int(f[11]) + int(f[12])) / os.sysconf('SC_CLK_TCK'), rss / 1024
    except (OSError, StopIteration):
        return None


def run(name, text, height, start_x, plan, odom_error, out, env):
    import rclpy
    from builtin_interfaces.msg import Time  # noqa: F401
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header, String
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    folder = out / name
    folder.mkdir(parents=True)
    log = open(folder / 'nodes.log', 'w')
    children = {
        'costmap': subprocess.Popen(['/opt/ros/humble/lib/nav2_costmap_2d/nav2_costmap_2d', '--ros-args', '--params-file', str(out / 'costmap.yaml')],
                                    stdout=log, stderr=log, env=env, start_new_session=True),
        'memory': subprocess.Popen(['/usr/bin/python3', '-B', str(MEMORY_NODE), '--ros-args', '-p', 'scan_topic:=/scan', '-p', 'publish_in_base_frame:=true'],
                                   stdout=log, stderr=log, env=env, start_new_session=True)}
    rclpy.init()
    try:
        node = rclpy.create_node('d51_world')
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        points_pub = node.create_publisher(PointCloud2, '/depth_obstacles/points', reliable)
        clear_pub = node.create_publisher(PointCloud2, '/depth_obstacles/clearing_points', reliable)
        scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        broadcaster, static = TransformBroadcaster(node), StaticTransformBroadcaster(node)
        got = {'grid': None, 'memory': None, 'status': None}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/costmap/costmap', lambda m: got.update(grid=m), latched)
        node.create_subscription(PointCloud2, '/collision_monitor/memory_points', lambda m: got.update(memory=m), qos_profile_sensor_data)
        node.create_subscription(String, '/collision_monitor/memory_status', lambda m: got.update(status=m.data), 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        def tf_msg(parent, child, t, q, stamp):
            m = TransformStamped()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, parent, child
            m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, t)
            m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = map(float, q)
            return m

        static.sendTransform([tf_msg(*row, node.get_clock().now().to_msg()) for row in TF])
        camera = Camera()
        angles = np.linspace(-math.radians(110), math.radians(110), 244)
        truth, odom = start_x, [start_x, 0.0, 0.0]         # 보고 odom (x, y, yaw)

        def send_odom():
            stamp = node.get_clock().now().to_msg()
            broadcaster.sendTransform(tf_msg('odom', 'base_footprint', (odom[0], odom[1], 0), (0, 0, math.sin(odom[2] / 2), math.cos(odom[2] / 2)), stamp))
            return stamp

        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            send_odom()
            executor.spin_once(timeout_sec=0.02)
        for step in ('configure', 'activate'):
            # activate 는 odom TF 가 계속 들어와야 끝난다 → 명령을 따로 띄우고 그동안 TF 를 보낸다
            cmd = subprocess.Popen(['ros2', 'lifecycle', 'set', '/costmap/costmap', step], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            limit = time.monotonic() + 40
            while cmd.poll() is None and time.monotonic() < limit:
                send_odom()
                executor.spin_once(timeout_sec=0.02)
            if cmd.poll() is None:
                cmd.kill()
            text_out = cmd.communicate()[0]
            log.write(f'lifecycle {step}: {text_out}\n')
            log.flush()
            if cmd.returncode or 'successful' not in text_out:
                raise RuntimeError(f'costmap {step} 실패: {text_out}')

        def publish(present):
            rel = [(FRONT_FACE - truth, FRONT_FACE + 0.10 - truth, -0.10, 0.10, height)] if present else []
            obstacles, clearing, _ = camera.projector.process(camera.render(rel))
            stamp = node.get_clock().now().to_msg()
            points_pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id='base_footprint'), obstacles))
            clear_pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id='base_footprint'), clearing))
            s = LaserScan()
            s.header.stamp, s.header.frame_id = stamp, 'laser_link'
            s.angle_min, s.angle_max, s.angle_increment = float(angles[0]), float(angles[-1]), float(angles[1] - angles[0])
            s.range_min, s.range_max = 0.12, 12.0
            s.ranges = [float(v) for v in laser(rel, angles)]
            scan_pub.publish(s)
            return obstacles

        def spin(seconds):
            stop = time.monotonic() + seconds
            while time.monotonic() < stop:
                send_odom()
                executor.spin_once(timeout_sec=0.01)

        # 준비: 첫 장면을 그대로 두고 기동 대기(결과에 넣지 않는다). removed_in_blind 처럼 상자가 있는 장면으로 시작한다.
        for _ in range(8):
            publish(plan[0][2])
            spin(0.12)
        rows, usage0, wall0 = [], {k: proc_usage(p.pid) for k, p in children.items()}, time.monotonic()
        period, t0 = 0.125, time.monotonic()
        scale, yaw_per_m = odom_error.get('scale', 1.0), odom_error.get('yaw_per_m', 0.0)
        for phase, (duration, speed, present) in enumerate(plan):
            if odom_error.get('clear_before_phase') == phase:
                # Nav2 복구 트리·웹 에이전트가 부르는 것과 같은 서비스. 응답을 기다리는 동안에도 TF 를 보낸다
                cmd = subprocess.Popen(['ros2', 'service', 'call', '/costmap/clear_entirely_costmap', 'nav2_msgs/srv/ClearEntireCostmap', '{}'],
                                       env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                while cmd.poll() is None:
                    publish(present)
                    spin(0.12)
                log.write(cmd.communicate()[0] + '\n')
                if cmd.returncode:
                    raise RuntimeError('clear 서비스 실패')
            for _ in range(max(1, int(round(duration / period)))):
                step_m = speed * period
                truth += step_m
                odom[2] += abs(step_m) * yaw_per_m
                odom[0] += step_m * scale * math.cos(odom[2])
                odom[1] += step_m * scale * math.sin(odom[2])
                send_odom()
                obstacles = publish(present)
                spin(period * 0.85)
                inzone = obstacles[(obstacles[:, 0] <= ZONE[1]) & (np.abs(obstacles[:, 1]) <= ZONE[2]) & (obstacles[:, 2] >= 0.025)] if len(obstacles) else obstacles
                row = {'t': round(time.monotonic() - t0, 2), 'phase': phase, 'present': present, 'box_front_rel_m': round(FRONT_FACE - truth, 3),
                       'live_depth_points': int(len(obstacles)), 'live_points_in_zone': int(len(inzone))}
                # 비용지도: 상자의 '참' 로봇 상대 위치를 보고 odom 으로 옮긴 곳(±1칸)의 치명 칸
                g = got['grid']
                if g is not None:
                    a = np.array(g.data, np.int16).reshape(g.info.height, g.info.width)
                    res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
                    jj, ii = np.nonzero(a >= 100)
                    cx, cy = ox + (ii + 0.5) * res - odom[0], oy + (jj + 0.5) * res - odom[1]
                    rx, ry = math.cos(odom[2]) * cx + math.sin(odom[2]) * cy, -math.sin(odom[2]) * cx + math.cos(odom[2]) * cy
                    front = FRONT_FACE - truth
                    near = (rx >= front - 0.06) & (rx <= front + 0.16) & (np.abs(ry) <= 0.16)
                    row['costmap_lethal_at_box'] = int(near.sum())
                    row['costmap_lethal_total'] = int(len(rx))
                    row['costmap_nearest_lethal_ahead_m'] = None
                    ahead = (np.abs(ry) <= ZONE[2]) & (rx > 0)
                    if ahead.any():
                        row['costmap_nearest_lethal_ahead_m'] = round(float(rx[ahead].min()), 3)
                m = got['memory']
                if m is not None:
                    p = np.array([[q[0], q[1]] for q in point_cloud2.read_points(m, field_names=('x', 'y'), skip_nans=True)], float).reshape(-1, 2)
                    row['memory_points_in_zone'] = int(((p[:, 0] >= ZONE[0]) & (p[:, 0] <= ZONE[1]) & (np.abs(p[:, 1]) <= ZONE[2])).sum()) if len(p) else 0
                    row['memory_points'] = int(len(p))
                if got['status']:
                    try:
                        row['memory_state'] = json.loads(got['status']).get('state')
                    except ValueError:
                        pass
                rows.append(row)
                rest = t0 + period * len(rows) - time.monotonic()
                if rest > 0:
                    spin(rest)
        wall = time.monotonic() - wall0
        usage = {}
        for k, p in children.items():
            u = proc_usage(p.pid)
            usage[k] = None if u is None or usage0[k] is None else {'cpu_pct_one_core': round(100 * (u[0] - usage0[k][0]) / wall, 1), 'rss_mb': round(u[1], 1)}
        result = {'name': name, 'description': text, 'box_height_m': height, 'odom_error': odom_error, 'plan': plan, 'wall_s': round(wall, 1),
                  'children_alive_at_end': {k: p.poll() is None for k, p in children.items()}, 'usage_laptop': usage, 'rows': rows}
        (folder / 'result.json').write_text(json.dumps(result, ensure_ascii=False))
        node.destroy_node()
        return result
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        for p in children.values():
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in children.values():
            try:
                p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        log.close()


def summarize(r):
    out = {}
    for phase in range(len(r['plan'])):
        rows = [x for x in r['rows'] if x['phase'] == phase]
        last = rows[-1]
        def frac(key, cond=lambda v: v > 0):
            v = [x[key] for x in rows if x.get(key) is not None]
            return None if not v else round(100 * sum(cond(i) for i in v) / len(v))
        out[f'phase{phase}'] = {'present': last['present'], 'end_box_front_rel_m': last['box_front_rel_m'],
                                'live_zone_frames_gt3_pct': frac('live_points_in_zone', lambda v: v > 3),
                                'costmap_at_box_pct': frac('costmap_lethal_at_box'), 'costmap_at_box_end': last.get('costmap_lethal_at_box'),
                                'memory_zone_gt3_pct': frac('memory_points_in_zone', lambda v: v > 3), 'memory_zone_end': last.get('memory_points_in_zone'),
                                'costmap_nearest_ahead_end_m': last.get('costmap_nearest_lethal_ahead_m'), 'memory_state_end': last.get('memory_state')}
    return out


def main(out, only=None):
    out = Path(out).resolve()
    if out.exists():
        sys.exit('출력 폴더가 이미 있음(새 이름을 쓴다)')
    out.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1')
    env = dict(os.environ)
    (out / 'costmap.yaml').write_text(yaml.safe_dump(costmap_params(), sort_keys=False))
    summary = {}
    for row in scenarios():
        if only and row[0] not in only:
            continue
        r = run(*row, out, env)
        summary[row[0]] = {'phases': summarize(r), 'usage_laptop': r['usage_laptop'], 'children_alive_at_end': r['children_alive_at_end'],
                           'frames': len(r['rows']), 'frames_without_costmap': sum('costmap_lethal_at_box' not in x for x in r['rows']),
                           'frames_without_memory': sum('memory_points' not in x for x in r['rows'])}
        print(row[0], json.dumps(summary[row[0]], ensure_ascii=False))
        sys.stdout.flush()
    (out / 'summary.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:] or None)
