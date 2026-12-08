#!/usr/bin/env python3
"""[Claude-06] 격리 확인: 모의 limo_base(/odom 50 Hz, /imu 100 Hz) → 입력 관문 → ekf_node(ekf_light.yaml). 3 s·5 s에 NaN·inf 값·공분산 주입.
사례 gate: 관문 경유(기대: 출력·TF 유한, TF 발행자 1개). 사례 bypass(양성 대조): EKF가 원 토픽을 직접 구독(기대: NaN 오염).
추가: 두 프로세스의 CPU 시간. 모두 노트북, 실차·limo_base 아님. tools/run.sh로만 실행."""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path
import rclpy
import yaml
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

L = Path(__file__).resolve().parents[1]
ROOT = L.parents[2]
EKF = ROOT / 'capstone_ws/install/robot_localization/lib/robot_localization/ekf_node'
NAN, INF = float('nan'), float('inf')
TICK = os.sysconf('SC_CLK_TCK')


def cpu_s(pid):
    s = open(f'/proc/{pid}/stat').read(); p = s[s.rfind(')') + 2:].split()
    return (int(p[11]) + int(p[12])) / TICK


def finite_odom(o):
    p, q, t = o.pose.pose.position, o.pose.pose.orientation, o.twist.twist
    return all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w, t.linear.x, t.angular.z, *o.pose.covariance, *o.twist.covariance))


def case(node, name, rundir, bypass):
    cfg = yaml.safe_load((L / 'config/ekf_light.yaml').read_text())
    if bypass:
        cfg['ekf_filter_node']['ros__parameters'].update(odom0='/odom', imu0='/imu')
    f = rundir / f'{name}.yaml'; f.write_text(yaml.safe_dump(cfg))
    procs = {'ekf': subprocess.Popen([str(EKF), '--ros-args', '--params-file', str(f)], stdout=open(rundir / f'{name}.ekf.log', 'x'), stderr=subprocess.STDOUT, start_new_session=True)}
    if not bypass:
        procs['gate'] = subprocess.Popen([sys.executable, '-s', '-B', str(L / 'ekf_gate/ekf_input_gate_node.py')], stdout=open(rundir / f'{name}.gate.log', 'x'), stderr=subprocess.STDOUT, start_new_session=True)
    po = node.create_publisher(Odometry, '/odom', 50); pi = node.create_publisher(Imu, '/imu', 10)
    out, tfs = [], []
    subs = [node.create_subscription(Odometry, '/odometry/filtered', lambda o: out.append((time.monotonic(), finite_odom(o), o.pose.pose.position.x, o.pose.pose.position.y)), 100),
            node.create_subscription(TFMessage, '/tf', lambda m: [tfs.append((time.monotonic(), math.isfinite(t.transform.translation.x + t.transform.rotation.w), t.header.frame_id, t.child_frame_id)) for t in m.transforms], 100)]
    try:
        end = time.monotonic() + 10
        want = 1
        while (po.get_subscription_count() < want or pi.get_subscription_count() < want) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if po.get_subscription_count() < 1:
            return {'name': name, 'verdict': 'INVALID', 'why': 'no subscriber'}
        t0 = time.monotonic(); c0 = {k: cpu_s(p.pid) for k, p in procs.items()}; k = 0; injected = []
        while time.monotonic() - t0 < 10.0:
            if time.monotonic() - t0 >= k * 0.01:
                el = time.monotonic() - t0; stamp = node.get_clock().now().to_msg()
                im = Imu(); im.header.stamp, im.header.frame_id = stamp, 'imu_link'; im.angular_velocity.z = 0.1
                im.angular_velocity_covariance = [1e-6, 0.0, 0.0, 0.0, 1e-6, 0.0, 0.0, 0.0, 1e-6]; im.orientation.w = 1.0
                od = Odometry(); od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, 'odom', 'base_link'; od.twist.twist.linear.x = 0.14; od.pose.pose.orientation.w = 1.0
                if bypass:                                           # 대조에는 정적 TF가 없으므로 EKF 기준 좌표계로 직접 보낸다
                    od.child_frame_id, im.header.frame_id = 'base_footprint', 'base_footprint'
                for key, at, fn in (('odom_nan_cov', 3.0, lambda: od.twist.covariance.__setitem__(0, NAN)), ('imu_nan_cov', 4.0, lambda: im.angular_velocity_covariance.__setitem__(8, NAN)),
                                    ('odom_nan_value', 5.0, lambda: setattr(od.twist.twist.linear, 'x', NAN)), ('imu_inf_value', 6.0, lambda: setattr(im.angular_velocity, 'z', INF)),
                                    ('odom_huge', 7.0, lambda: setattr(od.twist.twist.linear, 'x', 1e30))):
                    if key not in injected and el >= at and (key.startswith('imu') or k % 2 == 0):
                        fn(); injected.append(key)
                pi.publish(im)
                if k % 2 == 0:
                    po.publish(od)
                k += 1
            rclpy.spin_once(node, timeout_sec=0.001)
        dur = time.monotonic() - t0
        cpu = {k_: 100 * (cpu_s(p.pid) - c0[k_]) / dur for k_, p in procs.items() if p.poll() is None}
        tf_pubs = sorted({i.node_name for i in node.get_publishers_info_by_topic('/tf')})
        late = [o for o in out if o[0] - t0 > 3.2]
        r = {'name': name, 'injected': injected, 'out_n': len(out), 'out_nonfinite': sum(not o[1] for o in out), 'late_n': len(late), 'late_nonfinite': sum(not o[1] for o in late),
             'x_end': out[-1][2] if out else None, 'y_end': out[-1][3] if out else None, 'tf_n': len(tfs), 'tf_nonfinite': sum(not t[1] for t in tfs),
             'tf_pairs': sorted({(t[2], t[3]) for t in tfs}), 'tf_publishers': tf_pubs, 'rate_hz': len(out) / dur, 'cpu_percent_of_core': cpu,
             'alive': {k_: p.poll() is None for k_, p in procs.items()}}
        if r['out_n'] < 100 or len(injected) < 5:
            r['verdict'] = 'INVALID'
        elif bypass:
            r['verdict'] = 'CONTROL_CONTAMINATED' if r['late_nonfinite'] > 0 else 'CONTROL_FAILED'
        else:
            r['verdict'] = 'PASS' if r['out_nonfinite'] == 0 and r['tf_nonfinite'] == 0 and r['tf_n'] > 100 and tf_pubs == ['ekf_filter_node'] and 1.0 < r['x_end'] < 1.5 else 'FAIL'
        return r
    finally:
        for p in procs.values():
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(5)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL); p.wait(3)
        for s in subs:
            node.destroy_subscription(s)
        node.destroy_publisher(po); node.destroy_publisher(pi)
        t = time.monotonic()
        while time.monotonic() - t < 2.0:
            rclpy.spin_once(node, timeout_sec=0.05)


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '227', 'tools/run.sh로 실행'
    rundir = Path(sys.argv[1]).resolve(); rundir.mkdir(parents=True)
    rclpy.init(); node = rclpy.create_node('fake_limo_base')
    res = [case(node, 'gate', rundir, False), case(node, 'bypass_control', rundir, True)]
    (rundir / 'result.json').write_text(json.dumps(res, indent=1))
    for r in res:
        print(json.dumps(r), flush=True)
    node.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
