"""DIAGNOSTIC ONLY (isolated sim): run the unmodified Gate candidate with every timer/subscription/service callback timed.

usage: GATE_TIMING_TARGET=<gate_script.py> GATE_TIMING_OUT=<out.jsonl> python3 gate_callback_timing.py --ros-args ...
(used as GATE_SCRIPT by tests/web_mapping_isolated/stack.launch.py; the same ROS args reach the Gate)
Logs one JSON line per callback that took >= 30 ms, and every executor gap >= 100 ms between two callbacks (wall clock). The Gate's
logic is not changed: callbacks are wrapped at registration time; the node object and its decisions are the original module's.
"""
import importlib.util, json, os, sys, threading, time
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0', '77')
gate_path, out_path = os.environ['GATE_TIMING_TARGET'], os.environ['GATE_TIMING_OUT']
sys.argv = [gate_path] + sys.argv[1:]
import rclpy
from rclpy.node import Node

OUT = open(out_path, 'x'); LOCK = threading.Lock(); LAST_END = [None]


def log(rec):
    with LOCK: OUT.write(json.dumps(rec) + '\n'); OUT.flush()


def wrap(kind, name, cb):
    def timed(*a, **k):
        t0 = time.monotonic()
        if LAST_END[0] is not None and t0 - LAST_END[0] >= 0.1:
            log({'t': round(time.time(), 3), 'gap_ms': round((t0 - LAST_END[0]) * 1000, 1), 'next': f'{kind}:{name}'})
        try: return cb(*a, **k)
        finally:
            t1 = time.monotonic(); LAST_END[0] = t1
            if t1 - t0 >= 0.03: log({'t': round(time.time(), 3), 'cb': f'{kind}:{name}', 'ms': round((t1 - t0) * 1000, 1)})
    return timed


_ct, _cs, _csv = Node.create_timer, Node.create_subscription, Node.create_service
Node.create_timer = lambda self, period, cb, *a, **k: _ct(self, period, wrap('timer', getattr(cb, '__name__', '?') + f'@{period}', cb), *a, **k)
Node.create_subscription = lambda self, t, topic, cb, *a, **k: _cs(self, t, topic, wrap('sub', topic, cb), *a, **k)
Node.create_service = lambda self, t, name, cb, *a, **k: _csv(self, t, name, wrap('srv', name, cb), *a, **k)

spec = importlib.util.spec_from_file_location('__gate__', gate_path); mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
mod.main() if hasattr(mod, 'main') else None
