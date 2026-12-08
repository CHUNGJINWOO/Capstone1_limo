"""DIAGNOSTIC ONLY (isolated sim): run an UNMODIFIED Gate candidate with low-overhead tracing, to localise a status-publication stall.

Fault injection (diagnostic): GATE_TRACE_INJECT_S=D and SIGUSR2 -> the next control-timer callback is delayed by D seconds
(executor delay inside the live process, unlike a SIGSTOP freeze).

usage (as GATE_SCRIPT of tests/web_mapping_isolated/stack.launch.py):
  GATE_TRACE_TARGET=<gate.py> GATE_TRACE_DIR=<new dir> python3 gate_trace.py --ros-args ...

Recorded (monotonic ns = time.monotonic_ns(); ROS time = message stamps; nothing is computed in the callbacks beyond reading clocks):
  trace.jsonl  one row per event: scan rx (+ header stamp), cmd_vel_raw rx, callback start/end (scan / cmd_raw / control timer /
               other timers), publish of /cmd_vel (Gate output) and of the status topic
  probe.jsonl  every 0.05 s: sleep-overshoot of a probe thread (5 ms sleeps; GIL/OS delay), per-thread schedstat run_delay delta
               (time runnable but not running = OS scheduling delay), voluntary/involuntary context switches of the process
Interpretation (see the report): all threads late + run_delay up = OS/process stop; probe late but run_delay flat = Python GIL held
(a long callback / C call holding the GIL); callbacks on time but scans late/bursty = DDS delivery delay.
The wrapper only wraps callbacks and two publish methods at registration time; the Gate's decisions are the original code's.
"""
import importlib.util, json, os, sys, threading, time
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0', '77')
target, outdir = os.environ['GATE_TRACE_TARGET'], os.environ['GATE_TRACE_DIR']
if os.path.exists(outdir):                  # a restarted Gate in the same run gets its own subdirectory (never overwrites)
    outdir = os.path.join(outdir, f'restart_{os.getpid()}')
os.makedirs(outdir, exist_ok=False)
sys.argv = [target] + sys.argv[1:]
import rclpy
from rclpy.node import Node

EV = []                                     # (mono_ns, wall_s, kind, name, extra) appended from callbacks (list.append is atomic)
mono, wall = time.monotonic_ns, time.time


def flusher():
    f = open(os.path.join(outdir, 'trace.jsonl'), 'x'); i = 0
    while True:
        time.sleep(1.0)
        n = len(EV)
        for e in EV[i:n]:
            f.write(json.dumps({'m': e[0], 'w': round(e[1], 4), 'k': e[2], 'n': e[3], 'x': e[4]}) + '\n')
        f.flush(); i = n


def probe():
    """Separate thread: GIL / OS delay via sleep overshoot, and per-thread run_delay from schedstat."""
    f = open(os.path.join(outdir, 'probe.jsonl'), 'x'); prev = {}; last_emit = mono(); worst = 0
    def sched():
        out = {}
        for tid in os.listdir('/proc/self/task'):
            try:
                a = open(f'/proc/self/task/{tid}/schedstat').read().split(); out[tid] = int(a[1])   # [1] = run_delay ns
            except Exception: pass
        return out
    def ctx():
        v = iv = 0
        for line in open('/proc/self/status'):
            if line.startswith('voluntary_ctxt_switches'): v = int(line.split()[1])
            elif line.startswith('nonvoluntary_ctxt_switches'): iv = int(line.split()[1])
        return v, iv
    pctx = ctx()
    while True:
        t0 = mono(); time.sleep(0.005); over = (mono() - t0) / 1e6 - 5.0; worst = max(worst, over)
        if mono() - last_emit >= 50_000_000:
            s = sched(); d = {t: s[t] - prev.get(t, s[t]) for t in s}; prev = s; c = ctx()
            f.write(json.dumps({'m': mono(), 'w': round(wall(), 4), 'overshoot_max_ms': round(worst, 2),
                                'run_delay_ms_max_thread': round(max(d.values() or [0]) / 1e6, 2), 'run_delay_ms_sum': round(sum(d.values()) / 1e6, 2),
                                'ctx_vol': c[0] - pctx[0], 'ctx_invol': c[1] - pctx[1], 'threads': len(s)}) + '\n'); f.flush()
            pctx = c; worst = 0; last_emit = mono()


def stamp(msg):
    h = getattr(msg, 'header', None)
    return None if h is None else h.stamp.sec + h.stamp.nanosec * 1e-9


INJECT = {'pending': None}                  # GATE_TRACE_INJECT_S=<seconds>: on SIGUSR2 the NEXT control-timer callback sleeps that long
import signal as _signal
if os.environ.get('GATE_TRACE_INJECT_S'):
    _signal.signal(_signal.SIGUSR2, lambda *_: INJECT.update(pending=float(os.environ['GATE_TRACE_INJECT_S'])))


def wrap(kind, name, cb, want_stamp=False):
    def traced(*a, **k):
        if kind == 'timer' and name.startswith('control_loop') and INJECT['pending']:
            dur, INJECT['pending'] = INJECT['pending'], None
            EV.append((mono(), wall(), 'inject:start', name, dur)); time.sleep(dur); EV.append((mono(), wall(), 'inject:end', name, dur))
        EV.append((mono(), wall(), kind + ':start', name, stamp(a[0]) if want_stamp and a else None))
        try: return cb(*a, **k)
        finally: EV.append((mono(), wall(), kind + ':end', name, None))
    return traced


_ct, _cs, _cp = Node.create_timer, Node.create_subscription, Node.create_publisher
Node.create_timer = lambda self, period, cb, *a, **k: _ct(self, period, wrap('timer', f'{getattr(cb, "__name__", "?")}@{period}', cb), *a, **k)
Node.create_subscription = lambda self, t, topic, cb, *a, **k: _cs(self, t, topic, wrap('sub', topic, cb, want_stamp=topic in ('/scan',)), *a, **k)


def create_publisher(self, t, topic, *a, **k):
    pub = _cp(self, t, topic, *a, **k)
    if topic in ('/cmd_vel', '/stall_detector/status_json'):
        orig = pub.publish
        def publish(msg, _o=orig, _n=topic):
            x = None
            if _n == '/cmd_vel':
                x = [round(msg.linear.x, 4), round(msg.angular.z, 4)]
            else:
                try:
                    d = json.loads(msg.data); x = [d.get('state'), (d.get('fault_reasons') or [])[:2], d.get('status_seq')]
                except Exception: x = None
            EV.append((mono(), wall(), 'pub', _n, x))
            return _o(msg)
        pub.publish = publish
    return pub


Node.create_publisher = create_publisher
threading.Thread(target=flusher, daemon=True).start()
# GATE_TRACE_PROBE=0: no 5 ms probe thread (tests whether the probe's periodic wake-ups mask the stall; callback/publish trace stays)
if os.environ.get('GATE_TRACE_PROBE', '1') != '0': threading.Thread(target=probe, daemon=True).start()
else: open(os.path.join(outdir, 'probe.jsonl'), 'x').close()
spec = importlib.util.spec_from_file_location('__gate__', target); mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
mod.main()
