#!/usr/bin/env python3
"""epoch_crash_test.py - crash consistency of the candidate Gate's persistent fault_epoch under SIGKILL right after a fault entry.
A child process creates the REAL candidate Gate node (imported read-only, own ROS_DOMAIN_ID, localhost only, no spin), loads/creates the epoch file,
then on each 'F' line from stdin calls note_fault() and prints 'FAULTED <epoch>' (after note_fault returned). The parent SIGKILLs the child at a random
delay after that line (0..max_delay_ms). Afterwards a FRESH child boots on the same file (the real load path) and reports epoch_state / fault_epoch.
Checked per iteration: file parses (never torn), epoch on disk vs the epoch the killed process had reached (lost = disk < reached), the next boot's state.
SIGKILL keeps the OS page cache: this does NOT test power loss (fsync durability is not exercised by this test).
usage: source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=219 PYTHONNOUSERSITE=1 python3 tools/epoch_crash_test.py <gate.py> <label> <out.json> <work_dir> [iters] [max_delay_ms] [faults_per_iter]"""
import json, os, random, signal, subprocess, sys, time

CHILD = r'''
import importlib.util, json, os, sys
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
print('READY', json.dumps({'epoch_state': getattr(n, 'epoch_state', None), 'fault_epoch': n.fault_epoch, 'error': n.epoch_file_error}), flush=True)
if mode == 'boot': sys.exit(0)
for line in sys.stdin:
    if line.strip() == 'F':
        n.note_fault(['test:CRASH'], latch=True); print('FAULTED', n.fault_epoch, flush=True)
'''


def main():
    gate, label, out, work = sys.argv[1:5]
    iters = int(sys.argv[5]) if len(sys.argv) > 5 else 40; maxd = float(sys.argv[6]) if len(sys.argv) > 6 else 20.0; nf = int(sys.argv[7]) if len(sys.argv) > 7 else 1
    os.makedirs(work, exist_ok=True); child = os.path.join(work, 'child.py'); open(child, 'w').write(CHILD)
    env = dict(os.environ); rng = random.Random(20261115); rows = []
    for it in range(iters):
        d = os.path.join(work, f'it{it:03d}'); os.makedirs(d); f = os.path.join(d, 'gate_epoch_state.json')
        p = subprocess.Popen([sys.executable, child, gate, f, 'run'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, env=env, bufsize=1)
        ready = json.loads(p.stdout.readline().split(' ', 1)[1]); reached = ready['fault_epoch']; delay = rng.uniform(0.0, maxd)
        for k in range(nf):
            p.stdin.write('F\n'); p.stdin.flush(); line = p.stdout.readline()
            if not line.startswith('FAULTED'): break
            reached = int(line.split()[1])
        time.sleep(delay / 1000.0); p.send_signal(signal.SIGKILL); p.wait()
        raw = open(f).read() if os.path.exists(f) else None
        try: disk = json.loads(raw)['epoch']; torn = False
        except Exception: disk = None; torn = True
        b = subprocess.run([sys.executable, child, gate, f, 'boot'], capture_output=True, text=True, env=env, timeout=60)
        nxt = json.loads(b.stdout.split('READY ', 1)[1].splitlines()[0]) if 'READY ' in b.stdout else None
        rows.append(dict(it=it, delay_ms=round(delay, 2), boot_epoch=ready['fault_epoch'], reached=reached, disk=disk, torn=torn, lost=None if disk is None else reached - disk,
                         tmp_left=os.path.exists(f + '.tmp'), next_boot=nxt))
    lost = [r['lost'] for r in rows if r['lost'] is not None]
    summ = dict(label=label, gate=gate, iters=iters, max_delay_ms=maxd, faults_per_iter=nf, torn=sum(r['torn'] for r in rows), lost_any=sum(1 for x in lost if x > 0), lost_max=max(lost) if lost else None,
                next_boot_states=sorted({(r['next_boot'] or {}).get('epoch_state') for r in rows}, key=str),
                next_boot_regress_vs_reached=sum(1 for r in rows if r['next_boot'] and r['next_boot']['fault_epoch'] <= r['reached']),
                lost_delay_ms=[r['delay_ms'] for r in rows if r['lost']])
    json.dump(dict(summary=summ, rows=rows, note='SIGKILL keeps the page cache: power loss NOT tested'), open(out, 'w'), indent=1); print(json.dumps(summ))


if __name__ == '__main__':
    main()
