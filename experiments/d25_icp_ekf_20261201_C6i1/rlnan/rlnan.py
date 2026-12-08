#!/usr/bin/env python3
"""[Claude-06] robot_localization ekf_node(작업공간 3.6.0 설치본)의 공분산 NaN·inf 격리 확인. 전용 net·ipc·/dev/shm에서만 실행(tools/run.sh).
사례마다 새 ekf_node. 3 s 정상 → 이상 메시지 1개 → 3 s 정상. 출력 /odometry/filtered 의 유한성·값을 구간별로 센다.
대조: 'clean'(이상 없음), 'nan_value'(측정값 NaN: 원본은 해당 축 제외 → 유한해야 함)."""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path
import rclpy
import yaml
from nav_msgs.msg import Odometry

HERE = Path(__file__).resolve().parent
EKF = HERE.parents[2] / 'capstone_ws/install/robot_localization/lib/robot_localization/ekf_node'
NAN, INF = float('nan'), float('inf')
CASES = {  # 이름: (이상 메시지 변형, 거부 문턱)
    'clean': (None, None), 'nan_value': (('value', 0, NAN), None), 'nan_cov_vx': (('cov', 0, NAN), None), 'inf_cov_vx': (('cov', 0, INF), None),
    'nan_cov_unused_vz': (('cov', 14, NAN), None), 'nan_cov_vx_gate5': (('cov', 0, NAN), 5.0), 'neg_cov_vx': (('cov', 0, -1.0), None),
}


def params(gate, out):
    p = {'frequency': 30.0, 'two_d_mode': True, 'publish_tf': False, 'print_diagnostics': False, 'odom_frame': 'odom', 'base_link_frame': 'base_footprint',
         'world_frame': 'odom', 'odom0': '/t/odom_in', 'odom0_config': [False] * 6 + [True, True, False, False, False, True] + [False] * 3, 'odom0_queue_size': 10}
    if gate is not None:
        p['odom0_twist_rejection_threshold'] = gate
    Path(out).write_text(yaml.safe_dump({'ekf_filter_node': {'ros__parameters': p}}))


def msg(node, bad):
    m = Odometry()
    m.header.stamp = node.get_clock().now().to_msg(); m.header.frame_id = 'odom'; m.child_frame_id = 'base_footprint'
    m.twist.twist.linear.x = 0.1
    cov = [0.0] * 36
    for i in (0, 7, 14, 21, 28, 35):
        cov[i] = 0.01
    if bad:
        if bad[0] == 'value':
            m.twist.twist.linear.x = bad[2]
        else:
            cov[bad[1]] = bad[2]
    m.twist.covariance = cov
    return m


def finite(o):
    p, q, t = o.pose.pose.position, o.pose.pose.orientation, o.twist.twist
    return all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w, t.linear.x, t.linear.y, t.angular.z))


def run_case(node, name, bad, gate, rundir):
    cfg = rundir / (name + '.yaml'); params(gate, cfg)
    log = open(rundir / (name + '.ekf.log'), 'x')
    proc = subprocess.Popen([str(EKF), '--ros-args', '--params-file', str(cfg)], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    got = []
    sub = node.create_subscription(Odometry, '/odometry/filtered', lambda o: got.append((time.monotonic(), finite(o), o.twist.twist.linear.x, o.pose.pose.position.x,
                                   o.twist.covariance[0])), 50)
    pub = node.create_publisher(Odometry, '/t/odom_in', 20)
    try:
        end = time.monotonic() + 8
        while pub.get_subscription_count() < 1 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if pub.get_subscription_count() < 1:
            return {'name': name, 'verdict': 'INVALID', 'why': 'ekf subscription not discovered'}
        t_bad = None
        t0 = time.monotonic(); nxt = t0; sent_bad = False
        while time.monotonic() - t0 < 6.5:
            if time.monotonic() >= nxt:
                inject = bad is not None and not sent_bad and time.monotonic() - t0 >= 3.0
                pub.publish(msg(node, bad if inject else None))
                if inject:
                    sent_bad, t_bad = True, time.monotonic()
                nxt += 0.05
            rclpy.spin_once(node, timeout_sec=0.01)
        cut = t_bad if t_bad else t0 + 3.0
        before = [g for g in got if g[0] < cut]; after = [g for g in got if g[0] > cut + 0.2]
        r = {'name': name, 'gate': gate, 'before_n': len(before), 'before_finite': sum(g[1] for g in before), 'after_n': len(after),
             'after_finite': sum(g[1] for g in after), 'last_vx': repr(after[-1][2]) if after else None, 'last_x': repr(after[-1][3]) if after else None,
             'last_cov_vx': repr(after[-1][4]) if after else None, 'ekf_alive': proc.poll() is None}
        r['verdict'] = ('INVALID' if len(before) < 20 or r['before_finite'] != len(before) or len(after) < 20 else
                        'FINITE' if r['after_finite'] == len(after) else 'NON_FINITE_PERSISTS' if not after[-1][1] else 'TRANSIENT_NON_FINITE')
        return r
    finally:
        node.destroy_subscription(sub); node.destroy_publisher(pub)
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL); proc.wait(3)
        log.close()
        t = time.monotonic()
        while time.monotonic() - t < 1.0:
            rclpy.spin_once(node, timeout_sec=0.05)


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '232', 'tools/run.sh로 실행'
    rundir = HERE / 'runs' / sys.argv[1]; rundir.mkdir()
    rclpy.init(); node = rclpy.create_node('rlnan_rig')
    res = []
    for name, (bad, gate) in CASES.items():
        r = run_case(node, name, bad, gate, rundir); res.append(r); print(json.dumps(r), flush=True)
    (rundir / 'result.json').write_text(json.dumps(res, indent=1))
    ctl = {r['name']: r['verdict'] for r in res}
    print('대조 %s' % ('통과' if ctl.get('clean') == 'FINITE' and ctl.get('nan_value') == 'FINITE' else '실패: 결과를 판정에 쓰지 않음'))
    node.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
