#!/usr/bin/env python3
"""host_load.py - bounded, self-terminating host load for Gate latency tests (test tool; writes only inside <work_dir>).
modes: disk  = one writer: 32 MB chunks + fsync in a loop, keeping at most 4 files (128 MB) in <work_dir>
       cpu   = <n> busy-loop processes (os.nice 10)
       cpudisk = both. Stops after <seconds> or on SIGTERM; removes its files. Logs throughput to <work_dir>/load.jsonl.
usage: python3 -I tools/host_load.py <mode> <seconds> <work_dir> [n_cpu]"""
import json, multiprocessing as mp, os, signal, sys, time


def spin(deadline):
    os.nice(10)
    while time.time() < deadline: pass


def disk(deadline, work, log):
    os.nice(10); buf = os.urandom(1 << 20) * 32; k = 0
    while time.time() < deadline:
        f = os.path.join(work, f'load_{k % 4}.bin'); t0 = time.time()
        with open(f, 'wb') as fh: fh.write(buf); fh.flush(); os.fsync(fh.fileno())
        log.write(json.dumps(dict(k=k, mb=32, s=round(time.time() - t0, 4))) + '\n'); log.flush(); k += 1


def main():
    mode, secs, work = sys.argv[1], float(sys.argv[2]), sys.argv[3]; n = int(sys.argv[4]) if len(sys.argv) > 4 else 8
    os.makedirs(work, exist_ok=True); deadline = time.time() + secs; procs = []
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(SystemExit()))
    try:
        if mode in ('cpu', 'cpudisk'):
            procs = [mp.Process(target=spin, args=(deadline,), daemon=True) for _ in range(n)]
            for p in procs: p.start()
        if mode in ('disk', 'cpudisk'):
            with open(os.path.join(work, 'load.jsonl'), 'a') as log: disk(deadline, work, log)
        else:
            while time.time() < deadline: time.sleep(0.5)
    except SystemExit: pass
    finally:
        for p in procs: p.terminate()
        for k in range(4):
            try: os.remove(os.path.join(work, f'load_{k}.bin'))
            except OSError: pass


if __name__ == '__main__':
    main()
