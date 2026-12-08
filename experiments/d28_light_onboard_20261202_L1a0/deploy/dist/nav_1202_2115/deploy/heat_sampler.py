#!/usr/bin/env python3
"""[발열 원인 분리 시험용 계측, 미실행(실차)] 설치·root 없이 /proc·/sys만 읽는다. 사용: heat_sampler.py <새 파일> <초> [간격초=1]

학습 메모(왜 이 항목들인가)
  - 코어별 사용률·클럭·온도: 몇 개 코어가 동시에 터보 클럭일 때 온도가 튀는지 본다.
  - 프로세스·스레드 CPU: Edge 노드뿐 아니라 tailscaled·ksoftirqd·kworker 처럼 우리 코드 밖의 몫을 본다.
  - softirq(NET_RX/TX)·네트워크 바이트: 전송량에 따른 커널 처리 부하.
  - 같은 이름·명령의 중복 실행 수, OPENBLAS_NUM_THREADS 실제 환경값.
  패키지 전력(RAPL)은 root가 필요해 읽지 않는다 → 필요하면 사용자가 `sudo turbostat`을 함께 실행한다.
"""
import glob
import json
import os
import sys
import time

out, secs = sys.argv[1], float(sys.argv[2])
period = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
HZ = os.sysconf('SC_CLK_TCK')


def read(p):
    try:
        with open(p) as f:
            return f.read()
    except OSError:
        return None


def ticks():
    """스레드별 (pid, tid) -> (프로세스 이름, 스레드 이름, 누적 tick, 코어)."""
    r = {}
    for t in glob.glob('/proc/[0-9]*/task/[0-9]*/stat'):
        s = read(t)
        if not s:
            continue
        rest = s[s.rfind(')') + 2:].split()
        pid, tid = t.split('/')[2], t.split('/')[4]
        r[(pid, tid)] = (s[s.find('(') + 1:s.rfind(')')], int(rest[11]) + int(rest[12]), int(rest[36]))
    return r


names = {}


def pname(pid):
    if pid not in names:
        argv = [a for a in (read(f'/proc/{pid}/cmdline') or '').split('\0') if a]
        n = os.path.basename(argv[0]) if argv else (read(f'/proc/{pid}/comm') or '?').strip()
        if n.startswith('python') and len(argv) > 1:
            n = next((os.path.basename(a) for a in argv[1:] if not a.startswith('-')), n)
        node = next((a.split(':=')[1] for a in argv if a.startswith('__node:=')), '')
        env = read(f'/proc/{pid}/environ') or ''
        blas = next((e.split('=')[1] for e in env.split('\0') if e.startswith('OPENBLAS_NUM_THREADS=')), None)
        names[pid] = (node or n, blas)
    return names[pid]


def cpu():
    r = {}
    for line in read('/proc/stat').splitlines():
        if line.startswith('cpu'):
            p = line.split()
            v = [int(x) for x in p[1:9]]
            r[p[0]] = (sum(v), v[3] + v[4], v[6])                       # 전체, 유휴, softirq
    return r


def softirq():
    r = {}
    for line in read('/proc/softirqs').splitlines()[1:]:
        k, *v = line.split()
        if k in ('NET_RX:', 'NET_TX:', 'TIMER:', 'SCHED:'):
            r[k[:-1]] = sum(int(x) for x in v)
    return r


def net():
    r = {}
    for line in read('/proc/net/dev').splitlines()[2:]:
        k, v = line.split(':')
        v = v.split()
        if k.strip() in ('wlo1', 'tailscale0', 'lo'):
            r[k.strip()] = (int(v[0]), int(v[1]), int(v[8]), int(v[9]))      # rx B, rx pkt, tx B, tx pkt
    return r


sensors = {}
for h in glob.glob('/sys/class/hwmon/hwmon*'):
    if (read(h + '/name') or '').strip() == 'coretemp':
        for inp in glob.glob(h + '/temp*_input'):
            lab = (read(inp.replace('_input', '_label')) or os.path.basename(inp)).strip()
            sensors[lab] = inp
thr = sorted(glob.glob('/sys/devices/system/cpu/cpu*/thermal_throttle/*_throttle_count'))
freqs = sorted(glob.glob('/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq'), key=lambda p: int(p.split('/')[5][3:]))

f = open(out, 'x')
pt, pc, ps, pn, t0 = ticks(), cpu(), softirq(), net(), time.monotonic()
end = t0 + secs
while time.monotonic() < end:
    time.sleep(period)
    now = time.monotonic()
    dt, t0 = now - t0, now
    ct, cc, cs, cn = ticks(), cpu(), softirq(), net()
    thread, proc = [], {}
    for k, (comm, tk, core) in ct.items():
        if k in pt:
            u = (tk - pt[k][1]) / HZ / dt * 100
            if u > 0:
                n, blas = pname(k[0])
                e = proc.setdefault((k[0], n), [0.0, blas])
                e[0] += u
                thread.append((round(u, 1), n, comm, core))
    count = {}
    for pid in {k[0] for k in ct}:
        n = pname(pid)[0]
        count[n] = count.get(n, 0) + 1
    rec = {'t': round(time.time(), 3),
           'cpu': {k: round(100 * (1 - (cc[k][1] - pc[k][1]) / max(1, cc[k][0] - pc[k][0])), 1) for k in cc},
           'softirq_pct': {k: round(100 * (cc[k][2] - pc[k][2]) / max(1, cc[k][0] - pc[k][0]), 1) for k in cc},
           'freq_mhz': [int(read(p) or 0) // 1000 for p in freqs],
           'temp_c': {k: int(read(v) or 0) / 1000 for k, v in sensors.items()},
           'throttle': {k: sum(int(read(p) or 0) for p in thr if p.endswith(k)) for k in ('core_throttle_count', 'package_throttle_count')},
           'softirq_per_s': {k: round((cs[k] - ps[k]) / dt) for k in cs},
           'net_per_s': {k: [round((a - b) / dt) for a, b in zip(cn[k], pn[k])] for k in cn if k in pn},
           'proc': sorted([(round(v[0], 1), n, pid, v[1]) for (pid, n), v in proc.items() if v[0] >= 1.0], reverse=True),
           'threads': sorted(thread, reverse=True)[:12],
           'duplicates': {k: v for k, v in count.items() if v > 1 and any(s in k for s in ('node', 'astra', 'ydlidar', 'depth', 'gate', 'slam', 'bag', 'tailscale'))}}
    f.write(json.dumps(rec, ensure_ascii=False) + '\n')
    f.flush()
    os.fsync(f.fileno())
    pt, pc, ps, pn = ct, cc, cs, cn
