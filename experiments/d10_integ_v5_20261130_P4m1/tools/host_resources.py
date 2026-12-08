"""시험 동안 호스트 자원을 1 s마다 기록한다(읽기 전용: /proc, nvidia-smi). 사용: host_resources.py <출력 폴더>; SIGINT/SIGTERM으로 끝낸다.
출력: host_resources.csv(시각, CPU 전체 %, 가장 바쁜 코어 %, 1분 부하, 사용 RAM MiB, GPU %, VRAM MiB, GPU 온도 C, GPU 전력 W)
      host_summary.json(시작 시 다른 시험 후보 프로세스·GPU 사용 프로세스, 평균/최대, 경합 표시).
'경합'은 기록일 뿐 시험을 막지 않는다. 프로세스는 이름·PID·메모리만 남기고 명령행 전체는 남기지 않는다."""
import json
import os
import signal
import subprocess
import sys
import time

out = sys.argv[1]
stop = []
for s in (signal.SIGINT, signal.SIGTERM):
    signal.signal(s, lambda *_: stop.append(1))


def cpu_times():
    rows = {}
    with open('/proc/stat') as f:
        for line in f:
            if line.startswith('cpu'):
                v = line.split()
                n = [int(x) for x in v[1:9]]
                rows[v[0]] = (sum(n), n[3] + n[4])
    return rows


def smi(args):
    try:
        r = subprocess.run(['nvidia-smi'] + args, capture_output=True, text=True, timeout=3)
        return r.stdout.strip().splitlines() if r.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        return None


def gpu():
    r = smi(['--query-gpu=utilization.gpu,memory.used,temperature.gpu,power.draw', '--format=csv,noheader,nounits'])
    if not r:
        return ['', '', '', '']
    return [x.strip() for x in r[0].split(',')]


def gpu_procs():
    """compute와 graphics 프로세스 모두(pmon). 드라이버가 지원하지 않으면 빈 목록."""
    res = []
    for line in smi(['pmon', '-c', '1', '-s', 'm']) or []:
        v = line.split()
        if len(v) >= 5 and not line.startswith('#') and v[1].isdigit():
            res.append({'pid': int(v[1]), 'type': v[2], 'fb_mib': v[3], 'name': v[-1][:60]})
    return res


def other_tests():
    """다른 에이전트의 시험일 수 있는 프로세스(이 시험 시작 전에 이미 실행 중인 것)."""
    found = []
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) in (os.getpid(), os.getppid()):
            continue
        try:
            cmd = open('/proc/%s/cmdline' % d, 'rb').read().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        for key in ('fleet_server', 'ign gazebo', 'ros2 launch', 'colcon', 'pytest', 'tests/classify_failures', 'icp_ablation', 'synthetic_icp'):
            if key in cmd:
                found.append({'pid': int(d), 'match': key})
                break
    return found


summary = {'start': time.time(), 'cpus': os.cpu_count(), 'loadavg_start': os.getloadavg(), 'other_test_processes_at_start': other_tests(),
           'gpu_processes_at_start': gpu_procs()}
prev = cpu_times()
acc = []
with open(os.path.join(out, 'host_resources.csv'), 'w', buffering=1) as f:
    f.write('t,cpu_pct,core_max_pct,load1,mem_used_mib,gpu_pct,vram_mib,gpu_temp_c,gpu_power_w\n')
    parent = os.getppid()
    while not stop and os.getppid() == parent:          # 실행기가 죽으면 기록기도 끝난다
        time.sleep(1.0)
        cur = cpu_times()
        pct = {k: 100.0 * (1 - (cur[k][1] - prev[k][1]) / max(1, cur[k][0] - prev[k][0])) for k in cur if k in prev}
        prev = cur
        mem = dict(line.split(':') for line in open('/proc/meminfo'))
        used = (int(mem['MemTotal'].split()[0]) - int(mem['MemAvailable'].split()[0])) // 1024
        row = [round(pct.get('cpu', 0), 1), round(max((v for k, v in pct.items() if k != 'cpu'), default=0), 1), os.getloadavg()[0], used] + gpu()
        acc.append(row)
        f.write('%.1f,%s\n' % (time.time(), ','.join(str(x) for x in row)))


def stat(i):
    v = []
    for r in acc:
        try:
            v.append(float(r[i]))
        except (ValueError, TypeError):
            pass
    return {'mean': round(sum(v) / len(v), 1), 'max': max(v)} if v else None


summary.update(end=time.time(), samples=len(acc), gpu_processes_at_end=gpu_procs(),
               **{k: stat(i) for i, k in enumerate(('cpu_pct', 'core_max_pct', 'load1', 'mem_used_mib', 'gpu_pct', 'vram_mib', 'gpu_temp_c', 'gpu_power_w'))})
summary['contended'] = bool(summary['other_test_processes_at_start']) or summary['loadavg_start'][0] > 0.35 * (os.cpu_count() or 1)
json.dump(summary, open(os.path.join(out, 'host_summary.json'), 'w'), indent=1)
