"""Gate stall safety impact (isolated, test-only; ROS_LOCALHOST_ONLY=1, private domains, no driver, Gate output /cmd_vel_locked).

usage: python3 stall_injection.py --out <new dir> [--cases a,b] [--durations 0.2,0.35,0.5]
Per case a fresh domain, Gate candidate r12 (unmodified), the fake robot of ../gate_r11_input (integrates /cmd_vel_locked) and a writer
named fleet_motion_watchdog that keeps commanding 0.08 m/s. A stall of D seconds is injected while the robot moves:
  freeze_gate_<D>_hold      SIGSTOP of the Gate process; the simulated driver HOLDS its last command (no timeout)
  freeze_gate_<D>_timeout   same; the simulated driver stops 0.3 s after the last Gate output (command expiry)
  freeze_both_<D>_hold      Gate AND writer (watchdog) stopped together; driver holds
  freeze_both_<D>_timeout   same; driver timeout
  delay_*                   same four variants, but the Gate process stays alive and its control-timer callback is delayed by D
                            (diagnostic wrapper gate_trace.py, GATE_TRACE_INJECT_S) instead of a SIGSTOP freeze
Recorded: last Gate output before the stall, the output gap, Gate outputs and state in the 1 s after resume, and the simulated
robot's displacement during the stall and until it is stationary. This models the Gate/driver boundary only; it is NOT a measurement
of the real LIMO STM32 command timeout (unmeasured).
"""
import argparse, json, math, os, signal, subprocess, sys, threading, time
from pathlib import Path

HERE = Path(__file__).resolve().parent; IN = HERE.parent / 'gate_r11_input'
R12 = HERE.parents[1] / 'candidate_gate_r12/nodes/stall_detector_node.py'
BASE = {'enabled': True, 'enable_auto_reverse': False, 'enable_auto_rotate_recovery': False, 'require_operator_unlatch': True,
        'depth_mode': 'disabled', 'estimator_odom_topic': '/odom_nav2', 'input_exclusive_publishers': '[fleet_motion_watchdog]',
        'input_max_abs_linear_x': 0.20, 'input_max_abs_angular_z': 0.60}


def case_main(name, out, dom):
    mode, target, d, drv = name.split('_')[0], name.split('_')[1], float(name.split('_')[2]), name.split('_')[3]
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(dom), ROS2CLI_NO_DAEMON='1', ROS_LOG_DIR=str(out / 'roslog'))
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64MultiArray, String
    procs = {}; log = open(out / f'{name}.proc.log', 'w')
    def start(key, cmd, env=None):
        procs[key] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    def stop(key):
        p = procs.pop(key, None)
        if p and p.poll() is None:
            os.killpg(p.pid, signal.SIGCONT); os.killpg(p.pid, signal.SIGINT)
            try: p.wait(5)
            except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL); p.wait(5)
    gate_env = None
    if mode == 'delay':          # executor delay inside the live Gate process (diagnostic wrapper, unmodified Gate)
        gate_env = dict(os.environ, GATE_TRACE_TARGET=str(R12), GATE_TRACE_DIR=str(out / f'{name}_trace'), GATE_TRACE_INJECT_S=str(d))
    gate_cmd = [sys.executable, str(HERE / 'gate_trace.py') if mode == 'delay' else str(R12), '--ros-args', '-r', '__node:=stall_detector_node', '-r', '/cmd_vel:=/cmd_vel_locked']
    for k, v in BASE.items(): gate_cmd += ['-p', f'{k}:={str(v).lower() if isinstance(v, bool) else v}']
    rclpy.init(); obs = rclpy.create_node('stall_injection_observer')
    out_s, truth, status = [], [None], {}
    obs.create_subscription(Twist, '/cmd_vel_locked', lambda m: out_s.append((time.monotonic(), m.linear.x)), 50)
    obs.create_subscription(Float64MultiArray, '/e2e/ground_truth', lambda m: truth.__setitem__(0, (time.monotonic(), m.data[0], m.data[2])), 50)
    obs.create_subscription(String, '/stall_detector/status_json', lambda m: status.update(json.loads(m.data), _t=time.monotonic()), 10)
    ex = rclpy.executors.SingleThreadedExecutor(); ex.add_node(obs); threading.Thread(target=ex.spin, daemon=True).start()
    R = {'case': name, 'stall_s': d, 'stopped': target, 'driver': drv}
    try:
        start('sensors', [sys.executable, str(IN / 'fake_sensors.py')], env=dict(os.environ, SIM_DRIVER_TIMEOUT='0' if drv == 'hold' else '0.3'))
        start('gate', gate_cmd, env=gate_env)
        end = time.monotonic() + 20
        while status.get('state') != 'NORMAL' and time.monotonic() < end: time.sleep(.05)
        start('wd', [sys.executable, str(IN / 'twist_pub.py'), '0.08', '0', '--ros-args', '-r', '__node:=fleet_motion_watchdog'])
        end = time.monotonic() + 10
        while not (out_s and out_s[-1][1] > 0.05 and truth[0] and truth[0][2] > 0.05) and time.monotonic() < end: time.sleep(.05)
        time.sleep(1.0)
        x0 = truth[0][1]; t0 = time.monotonic()
        last_before = [s for s in out_s if s[0] <= t0][-1]
        victims = ['gate'] + (['wd'] if target == 'both' else [])
        if mode == 'delay':
            os.kill(procs['gate'].pid, signal.SIGUSR2)          # Gate's next control tick sleeps d
            if target == 'both': os.killpg(procs['wd'].pid, signal.SIGSTOP)
            time.sleep(d); x_stall_end = truth[0][1]
            if target == 'both': os.killpg(procs['wd'].pid, signal.SIGCONT)
        else:
            for k in victims: os.killpg(procs[k].pid, signal.SIGSTOP)
            time.sleep(d)
            x_stall_end = truth[0][1]
            for k in victims: os.killpg(procs[k].pid, signal.SIGCONT)
        t1 = time.monotonic(); time.sleep(1.5)
        after = [s for s in out_s if t1 <= s[0] <= t1 + 1.0]
        gap = [s for s in out_s if t0 < s[0] < t1]
        # robot displacement during the stall, and after resume until stationary
        x_end = truth[0][1]
        R.update(armed=True, last_output_before=round(last_before[1], 3), outputs_during_stall=len(gap),
                 first_outputs_after_resume=[round(v, 3) for _, v in after[:6]],
                 nonzero_after_resume=sum(1 for _, v in after if abs(v) > 1e-6),
                 gate_state_after=status.get('state'), gate_fault_after=(status.get('fault_reasons') or [])[:2],
                 moved_during_stall_m=round(x_stall_end - x0, 3), moved_total_after_stall_start_m=round(x_end - x0, 3),
                 commanded_motion_if_unstopped_m=round(0.08 * d, 3))
    finally:
        for k in list(procs): stop(k)
        (out / f'{name}.json').write_text(json.dumps(R, indent=1, default=str))
        ex.shutdown(); rclpy.try_shutdown()


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--out', required=True); ap.add_argument('--case'); ap.add_argument('--dom', type=int)
    ap.add_argument('--durations', default='0.2,0.35,0.5'); ap.add_argument('--cases')
    a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True, exist_ok=bool(a.case))
    if a.case: case_main(a.case, out, a.dom); sys.exit(0)
    names = [f'{k}_{t}_{d}_{m}' for k in ('freeze', 'delay') for d in a.durations.split(',') for t in ('gate', 'both') for m in ('hold', 'timeout')]
    if a.cases: names = [n for n in names if any(c in n for c in a.cases.split(','))]
    for i, n in enumerate(names):
        print('==', n, flush=True)
        subprocess.run([sys.executable, __file__, '--out', str(out), '--case', n, '--dom', str(180 + i)], timeout=90)
