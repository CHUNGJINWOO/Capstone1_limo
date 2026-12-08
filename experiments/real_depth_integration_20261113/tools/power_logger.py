#!/usr/bin/env python3
"""READ-ONLY power/health logger for the real LIMO. Subscribes only; never publishes, never calls services/actions.

Why: on 2026-11-13 the LIMO lost power abruptly 4 times and the stack's monitor.jsonl / journald lost the last seconds
before each cut. This logger writes one JSON line per second and fsync()s every line, so the last second before a
power cut is on disk after reboot.

Per line: wall time, uptime, battery_voltage (+ motion_mode/error/vehicle_state from /limo_status, message age),
Gate status JSON (/stall_detector/status_json, last message), depth status (/auto_mapping/depth_status), load average,
RAM, CPU temperatures (/sys/class/thermal), and the number of USB 'disconnect' lines in the kernel log is NOT read here
(read journalctl after the event).

Usage (LIMO, same ROS_DOMAIN_ID=77 / ROS_LOCALHOST_ONLY=1 as the stack; works with or without the stack):
  python3 power_logger.py --out ~/.local/state/limo-power-log/$(date +%Y%m%d_%H%M%S).jsonl
  python3 power_logger.py --selftest            # no ROS needed: writes 3 lines from /proc to check the fsync path
Stop with Ctrl+C or SIGTERM.
"""
import argparse
import glob
import json
import os
import signal
import sys
import time


def read_loadavg():
    try:
        return [float(x) for x in open('/proc/loadavg').read().split()[:3]]
    except Exception:
        return None


def read_meminfo():
    try:
        m = {}
        for line in open('/proc/meminfo'):
            k, v = line.split(':', 1)
            if k in ('MemTotal', 'MemAvailable'):
                m[k] = int(v.split()[0]) // 1024
        return {'ram_total_mb': m.get('MemTotal'), 'ram_avail_mb': m.get('MemAvailable')}
    except Exception:
        return None


def read_temps():
    out = {}
    for z in sorted(glob.glob('/sys/class/thermal/thermal_zone*')):
        try:
            out[os.path.basename(z)] = round(int(open(z + '/temp').read()) / 1000.0, 1)
        except Exception:
            pass
    return out


def read_uptime():
    try:
        return float(open('/proc/uptime').read().split()[0])
    except Exception:
        return None


def line_dict(state, now_wall, now_mono):
    s = state
    return {
        'wall': round(now_wall, 3),
        'uptime_s': read_uptime(),
        'battery_v': s.get('battery_v'),
        'limo': s.get('limo'),
        'limo_age_s': None if s.get('limo_mono') is None else round(now_mono - s['limo_mono'], 3),
        'gate': s.get('gate'),
        'depth_status': s.get('depth'),
        'load': read_loadavg(),
        'mem': read_meminfo(),
        'temps_c': read_temps(),
    }


def write_line(fh, obj):
    fh.write(json.dumps(obj, ensure_ascii=False) + '\n')
    fh.flush()
    os.fsync(fh.fileno())          # the whole point: survive an abrupt power cut


def selftest(path):
    with open(path, 'a') as fh:
        for _ in range(3):
            write_line(fh, line_dict({}, time.time(), time.monotonic()))
            time.sleep(0.2)
    print('selftest wrote 3 fsync()ed lines to', path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--hz', type=float, default=1.0)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    out = os.path.expanduser(a.out)
    os.makedirs(os.path.dirname(out), mode=0o700, exist_ok=True)
    if a.selftest:
        return selftest(out)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    state = {}

    class Logger(Node):
        def __init__(self):
            super().__init__('power_logger_readonly')
            try:
                from limo_msgs.msg import LimoStatus
                self.create_subscription(LimoStatus, '/limo_status', self.on_limo, qos_profile_sensor_data)
            except Exception as e:
                state['limo'] = {'error': f'limo_msgs unavailable: {type(e).__name__}'}
            self.create_subscription(String, '/stall_detector/status_json', self.on_gate, 10)
            self.create_subscription(String, '/auto_mapping/depth_status', self.on_depth, 10)

        def on_limo(self, m):
            state['battery_v'] = float(m.battery_voltage)
            state['limo'] = {'vehicle_state': int(m.vehicle_state), 'control_mode': int(m.control_mode),
                             'motion_mode': int(m.motion_mode), 'error_code': int(getattr(m, 'error_code', -1))}
            state['limo_mono'] = time.monotonic()

        def on_gate(self, m):
            try:
                d = json.loads(m.data)
                keep = ('state', 'cmd_blocked', 'failsafe_events', 'stall_events', 'wheel_odom_stale', 'est_odom_stale',
                        'depth_mode', 'depth_state', 'depth_code', 'depth_stale', 'icp_inliers', 'min_front_scan_m')
                state['gate'] = {k: d.get(k) for k in keep if k in d}
            except Exception:
                state['gate'] = {'unparsable': True}

        def on_depth(self, m):
            try:
                d = json.loads(m.data)
                state['depth'] = {k: d.get(k) for k in ('state', 'code', 'valid_points', 'obstacle_points') if k in d}
            except Exception:
                state['depth'] = {'unparsable': True}

    stop = {'v': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__('v', True))
    rclpy.init()
    node = Logger()
    period = 1.0 / a.hz
    nxt = time.monotonic()
    with open(out, 'a') as fh:
        print('logging to', out, flush=True)
        try:
            while rclpy.ok() and not stop['v']:
                rclpy.spin_once(node, timeout_sec=0.05)
                if time.monotonic() >= nxt:
                    nxt += period
                    write_line(fh, line_dict(state, time.time(), time.monotonic()))
        except KeyboardInterrupt:
            pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
