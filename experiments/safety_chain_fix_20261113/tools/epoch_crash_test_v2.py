#!/usr/bin/env python3
"""epoch_crash_test_v2.py - like epoch_crash_test.py, but measures what OTHER components could have seen: a thread in the child emulates the status
publisher and prints 'PUB <epoch>' every 1 ms with the value the candidate's status JSON would carry (r5+: published_epoch(); older candidates: the
in-memory fault_epoch, which is what their status publishes). The parent sends F (note_fault) commands, SIGKILLs at a random delay and then reads
everything the child printed before dying. lost = max published - epoch on disk; next boot must report an epoch > every published value.
SIGKILL keeps the OS page cache: power loss is NOT tested.
usage: source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=219 PYTHONNOUSERSITE=1 python3 tools/epoch_crash_test_v2.py <gate.py> <label> <out.json> <work_dir> [iters] [max_delay_ms] [faults_per_iter] [fault_spacing_ms]"""
import json, os, random, signal, subprocess, sys, time

CHILD = r'''
import importlib.util, json, os, sys, threading, time
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
import rclpy
from rclpy.parameter import Parameter
path, f, mode = sys.argv[1], sys.argv[2], sys.argv[3]
spec = importlib.util.spec_from_file_location('g', path); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
rclpy.init()
ov = [Parameter(k, value=v) for k, v in dict(depth_mode='disabled', require_wheel_odom=False, tf_checks=[''], latch_safety_faults=True, epoch_state_file=f).items()]
orig = rclpy.node.Node.__init__
def init(self, name, **kw): orig(self, name, parameter_overrides=ov, **kw)
rclpy.node.Node.__init__ = init
n = G.StallDetectorNode(); n.timer.cancel()
pub = n.published_epoch if hasattr(n, 'published_epoch') else (lambda: n.fault_epoch)
print('READY', json.dumps({'epoch_state': getattr(n, 'epoch_state', None), 'fault_epoch': n.fault_epoch, 'published': pub(), 'boot_id': n.boot_id, 'error': n.epoch_file_error}), flush=True)
if mode == 'boot': sys.exit(0)
def emit():
    while True: print('PUB', pub(), flush=True); time.sleep(0.001)
started = False
for line in sys.stdin:
    if line.startswith('F'):
        if not started: threading.Thread(target=emit, daemon=True).start(); started = True
        n.note_fault(['test:CRASH'], latch=True); print('FAULTED', n.fault_epoch, flush=True)
'''


def main():
    gate, label, out, work = sys.argv[1:5]
    iters = int(sys.argv[5]) if len(sys.argv) > 5 else 40; maxd = float(sys.argv[6]) if len(sys.argv) > 6 else 20.0
    nf = int(sys.argv[7]) if len(sys.argv) > 7 else 1; spacing = float(sys.argv[8]) if len(sys.argv) > 8 else 0.0
    os.makedirs(work, exist_ok=True); child = os.path.join(work, 'child.py'); open(child, 'w').write(CHILD)
    rng = random.Random(20261116); rows = []
    for it in range(iters):
        d = os.path.join(work, f'it{it:03d}'); os.makedirs(d); f = os.path.join(d, 'gate_epoch_state.json')
        p = subprocess.Popen([sys.executable, child, gate, f, 'run'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        ready = json.loads(p.stdout.readline().split(' ', 1)[1]); delay = rng.uniform(0.0, maxd)
        for k in range(nf):
            p.stdin.write('F\n'); p.stdin.flush()
            if spacing: time.sleep(spacing / 1000.0)
        time.sleep(delay / 1000.0); p.send_signal(signal.SIGKILL); rest = p.stdout.read(); p.wait()
        pubs = [int(l.split()[1]) for l in rest.splitlines() if l.startswith('PUB ') and l.split()[1] not in ('None',)]
        inmem = [int(l.split()[1]) for l in rest.splitlines() if l.startswith('FAULTED ')]
        raw = open(f).read() if os.path.exists(f) else None
        try: disk = json.loads(raw)['epoch']; torn = False
        except Exception: disk = None; torn = True
        b = subprocess.run([sys.executable, child, gate, f, 'boot'], capture_output=True, text=True, timeout=60)
        nxt = json.loads(b.stdout.split('READY ', 1)[1].splitlines()[0]) if 'READY ' in b.stdout else None
        maxpub = max(pubs) if pubs else ready['published']
        rows.append(dict(it=it, delay_ms=round(delay, 2), boot=ready['fault_epoch'], faults_done=len(inmem), inmem_max=max(inmem) if inmem else None, published_max=maxpub,
                         disk=disk, torn=torn, published_lost=None if disk is None or maxpub is None else maxpub - disk,
                         inmem_ahead_of_disk=None if disk is None or not inmem else max(inmem) - disk, next_boot=nxt,
                         next_boot_gt_all_published=bool(nxt and maxpub is not None and nxt['fault_epoch'] > maxpub)))
    pl = [r['published_lost'] for r in rows if r['published_lost'] is not None]
    summ = dict(label=label, gate=gate, iters=iters, max_delay_ms=maxd, faults_per_iter=nf, fault_spacing_ms=spacing, torn=sum(r['torn'] for r in rows),
                published_epoch_lost=sum(1 for x in pl if x > 0), published_lost_max=max(pl) if pl else None,
                inmem_ahead_of_disk=sum(1 for r in rows if (r['inmem_ahead_of_disk'] or 0) > 0),
                next_boot_not_above_published=sum(1 for r in rows if not r['next_boot_gt_all_published']),
                next_boot_states=sorted({(r['next_boot'] or {}).get('epoch_state') for r in rows}, key=str))
    json.dump(dict(summary=summ, rows=rows, note='SIGKILL keeps the page cache: power loss NOT tested'), open(out, 'w'), indent=1); print(json.dumps(summ))


if __name__ == '__main__':
    main()
