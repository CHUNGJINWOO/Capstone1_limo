"""[d45] 자원·시간 감시. 조건을 넘으면 StopRun을 던지고 호출자는 checkpoint를 저장한 뒤 끝낸다."""
import datetime
import shutil
import subprocess
import time

KST = datetime.timezone(datetime.timedelta(hours=9))
DEADLINE = datetime.datetime(2026, 12, 5, 6, 30, tzinfo=KST).timestamp()   # 사용자 상한 07:00보다 30분 앞
MIN_MEM_AVAILABLE_GIB = 3.0
MAX_GPU_TEMP_C = 85
MIN_DISK_FREE_GIB = 100
MAX_SWAP_IN_PAGES_PER_S = 2000   # 지속적인 swap-in은 메모리 압박 신호


class StopRun(RuntimeError):
    pass


def meminfo():
    m = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':', 1)
            m[k] = int(v.split()[0]) / 1024**2
    return m


def _pswpin():
    with open('/proc/vmstat') as f:
        for line in f:
            if line.startswith('pswpin '):
                return int(line.split()[1])
    return 0


_last = [time.monotonic(), _pswpin(), 0]


def snapshot():
    m = meminfo()
    gpu = subprocess.run(['nvidia-smi', '--query-gpu=temperature.gpu,memory.used,utilization.gpu,power.draw', '--format=csv,noheader,nounits'],
                         capture_output=True, text=True, timeout=10).stdout.strip().split(', ')
    now, pages = time.monotonic(), _pswpin()
    rate = (pages - _last[1]) / max(now - _last[0], 1e-3)
    _last[0], _last[1] = now, pages
    _last[2] = _last[2] + 1 if rate > MAX_SWAP_IN_PAGES_PER_S else 0
    return {'epoch': time.time(), 'mem_available_gib': round(m['MemAvailable'], 2), 'swap_used_gib': round(m['SwapTotal'] - m['SwapFree'], 2),
            'swapin_pages_s': round(rate), 'gpu_temp_c': float(gpu[0]), 'gpu_mem_mib': float(gpu[1]), 'gpu_util': float(gpu[2]),
            'disk_free_gib': round(shutil.disk_usage('/home').free / 1024**3)}


def check(extra_seconds=0):
    s = snapshot()
    reason = None
    if time.time() + extra_seconds > DEADLINE:
        reason = 'DEADLINE_0630_KST'
    elif s['mem_available_gib'] < MIN_MEM_AVAILABLE_GIB:
        reason = 'LOW_MEMORY'
    elif s['gpu_temp_c'] >= MAX_GPU_TEMP_C:
        reason = 'GPU_OVERHEAT'
    elif s['disk_free_gib'] < MIN_DISK_FREE_GIB:
        reason = 'LOW_DISK'
    elif _last[2] >= 3:
        reason = 'SUSTAINED_SWAP_IN'
    if reason:
        raise StopRun(f'{reason} {s}')
    return s
