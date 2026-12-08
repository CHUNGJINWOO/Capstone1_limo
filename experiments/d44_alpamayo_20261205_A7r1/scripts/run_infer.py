"""[d44] Alpamayo 2 Edge for Robotics 공식 WaypointPolicy를 오프라인으로 실행하고 자원을 계측한다.

시스템 역할: 입력(전방 RGB JPEG 목록 + 영어 명령) → 모델 → 8개 자세 → JSONL. 로봇·ROS·네트워크 명령 경로가 없다.

알고리즘: 영상과 명령을 VLM이 한 번 읽어(prefix) 그 결과를 조건으로, Gaussian 잡음에서 시작한 [8,3] 값을
flow matching ODE로 10번 적분(Euler)해 waypoint로 만든다. seed는 시작 잡음을 정한다. 따라서 seed가 다르면
같은 화면·같은 명령에서도 다른 후보가 나온다. 모델은 후보의 신뢰도를 주지 않는다.

좌표·단위: 각 행은 [forward_m, left_m, yaw_rad]. 원점은 '마지막(현재) 프레임 시점의 로봇 몸체'이고 점끼리 누적하지 않는다.
x 전방 +, y 왼쪽 +, yaw 왼쪽 회전 +. 실내(indoor) 모드의 8개는 '이동 단계 순서'이며 시간 간격이 정의되지 않는다.

보호 장치: 시작 전 가용 메모리를 확인하고, 실행 중 가용 메모리가 한도 아래로 떨어지면 스스로 종료한다
(다른 작업·서비스를 swap/OOM으로 밀어내지 않기 위해서다).

사용: python run_infer.py --jobs jobs.json --out results.jsonl [--device cuda|cpu]
"""
import argparse
import hashlib
import json
import os
import resource
import subprocess
import sys
import threading
import time
from pathlib import Path

MODEL_REV = '633166207f038c0f2f986b98bb2237e081f07c0d'
CODE_REV = '43ad0a2734b3ffdf848ef3bb41ceb26019d3aaf8'
FLOOR_GB = 1.5                      # 실행 중 시스템 가용 메모리 하한


def meminfo():
    d = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':')
            d[k] = int(v.split()[0]) / 1048576          # GiB
    return d


def proc_status(key):
    with open('/proc/self/status') as f:
        for line in f:
            if line.startswith(key + ':'):
                return int(line.split()[1]) / 1048576   # GiB
    return None


def cpu_times():
    with open('/proc/stat') as f:
        v = list(map(int, f.readline().split()[1:9]))
    return sum(v), v[3] + v[4]                          # 전체, idle+iowait


class Sampler(threading.Thread):
    """0.5초마다 GPU(nvidia-smi)·프로세스 RSS·시스템 가용 메모리·swap·CPU 사용률을 기록한다."""

    def __init__(self, gpu):
        super().__init__(daemon=True)
        self.gpu, self.rows, self.stop = gpu, [], threading.Event()

    def run(self):
        last_total, last_idle = cpu_times()
        last_proc, last_t = time.process_time(), time.monotonic()
        while not self.stop.wait(0.5):
            m = meminfo()
            total, idle = cpu_times()
            now, proc = time.monotonic(), time.process_time()
            row = {'t': now, 'rss_gib': proc_status('VmRSS'), 'avail_gib': m['MemAvailable'],
                   'swap_used_gib': m['SwapTotal'] - m['SwapFree'],
                   'sys_cpu_pct': 100 * (1 - (idle - last_idle) / max(1, total - last_total)),
                   'proc_cpu_pct': 100 * (proc - last_proc) / max(1e-6, now - last_t)}
            last_total, last_idle, last_proc, last_t = total, idle, proc, now
            if self.gpu:
                try:
                    out = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,utilization.gpu,temperature.gpu,power.draw',
                                          '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=3).stdout
                    mem, util, temp, power = [x.strip() for x in out.splitlines()[0].split(',')]
                    row.update(gpu_mem_mib=float(mem), gpu_util_pct=float(util), gpu_temp_c=float(temp), gpu_power_w=power)
                except Exception as exc:                # 계측 실패는 값 없음으로 남긴다
                    row['gpu_error'] = str(exc)[:80]
            self.rows.append(row)
            if m['MemAvailable'] < FLOOR_GB:
                print(f'ABORT: MemAvailable {m["MemAvailable"]:.2f} GiB < {FLOOR_GB}', file=sys.stderr, flush=True)
                os._exit(3)

    def summary(self, t0, t1):
        r = [x for x in self.rows if t0 <= x['t'] <= t1 + 0.6] or self.rows[-1:]
        out = {}
        for k, f in (('rss_gib', max), ('avail_gib', min), ('swap_used_gib', max), ('gpu_mem_mib', max),
                     ('gpu_temp_c', max)):
            v = [x[k] for x in r if k in x]
            if v:
                out[('min_' if f is min else 'max_') + k] = round(f(v), 3)
        for k in ('sys_cpu_pct', 'proc_cpu_pct', 'gpu_util_pct'):
            v = [x[k] for x in r if k in x]
            if v:
                out['mean_' + k] = round(sum(v) / len(v), 1)
        out['samples'] = len(r)
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--device', default='cuda', choices=['cuda', 'cpu'])
    ap.add_argument('--threads', type=int, default=0)
    a = ap.parse_args()
    if Path(a.out).exists():
        sys.exit(f'{a.out} exists: 실험 기록은 덮어쓰지 않는다')
    need = 8.0 if a.device == 'cuda' else 13.0          # GPU: 로딩 중 BF16 사본, CPU: FP32 전체(약 10 GB)+작업공간
    m = meminfo()
    if m['MemAvailable'] < need:
        sys.exit(f'가용 메모리 {m["MemAvailable"]:.1f} GiB < 필요 {need} GiB: 실행하지 않음')
    jobs = json.loads(Path(a.jobs).read_text())['jobs']

    sampler = Sampler(a.device == 'cuda'); sampler.start()
    t = time.monotonic()
    import numpy as np
    import torch
    from PIL import Image
    from alpamayo2_edge_robotics.policy import WaypointPolicy
    import_s = time.monotonic() - t
    if a.threads:
        torch.set_num_threads(a.threads)

    out = open(a.out, 'x')

    def emit(rec):
        out.write(json.dumps(rec, ensure_ascii=False) + '\n'); out.flush()

    cuda = a.device == 'cuda'
    env = {'kind': 'env', 'device': a.device, 'torch': torch.__version__, 'torch_cuda': torch.version.cuda,
           'python': sys.version.split()[0], 'threads': torch.get_num_threads(), 'model_rev': MODEL_REV,
           'code_rev': CODE_REV, 'attn': 'sdpa', 'dtype': 'bfloat16' if cuda else 'float32',
           'start_avail_gib': round(m['MemAvailable'], 2), 'import_s': round(import_s, 2)}
    if cuda:
        env.update(gpu=torch.cuda.get_device_name(0), capability=list(torch.cuda.get_device_capability()),
                   arch_list=torch.cuda.get_arch_list(), bf16=torch.cuda.is_bf16_supported(),
                   vram_total_gib=round(torch.cuda.get_device_properties(0).total_memory / 2**30, 3))
    emit(env)
    t = time.monotonic()
    try:
        policy = WaypointPolicy(os.environ['EDGE_ROBOTICS_MODEL'], device=a.device, attn_implementation='sdpa')
        if cuda:
            torch.cuda.synchronize()
    except Exception as exc:
        emit({'kind': 'load', 'ok': False, 'error': f'{type(exc).__name__}: {str(exc)[:500]}',
              'resources': sampler.summary(t, time.monotonic())})
        raise
    t1 = time.monotonic()
    rec = {'kind': 'load', 'ok': True, 'load_s': round(t1 - t, 2), 'resources': sampler.summary(t, t1),
           'dtype_actual': str(next(policy.model.parameters()).dtype),
           'params_b': round(sum(p.numel() for p in policy.model.parameters()) / 1e9, 4)}
    if cuda:
        rec.update(torch_alloc_gib=round(torch.cuda.memory_allocated() / 2**30, 3),
                   torch_peak_alloc_gib=round(torch.cuda.max_memory_allocated() / 2**30, 3),
                   torch_peak_reserved_gib=round(torch.cuda.max_memory_reserved() / 2**30, 3))
    emit(rec)
    print('loaded', rec['load_s'], 's', flush=True)

    call = 0
    for job in jobs:
        frames = [np.asarray(Image.open(p).convert('RGB'), dtype=np.uint8) for p in job['frames']]
        digest = hashlib.sha256(b''.join(f.tobytes() for f in frames)).hexdigest()[:16]
        for n, seed in enumerate(job['seeds']):
            r = {'kind': 'predict', 'job': job['id'], 'goal': job['goal'], 'seed': seed, 'run': n, 'call': call,
                 'n_frames': len(frames), 'frame_indices': job['frame_indices'], 'frames_sha256': digest,
                 'frame_files': job['frames'], 'meta': job.get('meta')}
            if cuda:
                torch.cuda.reset_peak_memory_stats()
            t = time.monotonic()
            try:
                batch = policy.pack(job['goal'], frames, job['frame_indices'], embodiment='indoor')
                ids = batch['inputs']['input_ids']
                r['tokens'] = int(batch['inputs']['attention_mask'].sum())
                r['image_tokens'] = int((ids == policy.config.vlm_config.image_token_id).sum())
                tp = time.monotonic()
                actions = policy.sample(batch, seed=seed)[0]
                if cuda:
                    torch.cuda.synchronize()
                t1 = time.monotonic()
                w = actions.numpy()
                r.update(ok=True, pack_s=round(tp - t, 4), sample_s=round(t1 - tp, 4), total_s=round(t1 - t, 4),
                         shape=list(w.shape), dtype=str(w.dtype), finite=bool(np.isfinite(w).all()),
                         waypoints=[[round(float(x), 5) for x in row] for row in w])
            except Exception as exc:
                t1 = time.monotonic()
                r.update(ok=False, total_s=round(t1 - t, 3), error=f'{type(exc).__name__}: {str(exc)[:500]}')
            if cuda:
                r.update(torch_peak_alloc_gib=round(torch.cuda.max_memory_allocated() / 2**30, 3),
                         torch_peak_reserved_gib=round(torch.cuda.max_memory_reserved() / 2**30, 3))
            r['resources'] = sampler.summary(t, t1)
            emit(r)
            print(call, job['id'], seed, r.get('total_s'), 'ok' if r['ok'] else r['error'][:200], flush=True)
            call += 1
            if not r['ok'] and call == 1:
                break                                    # 첫 추론부터 실패하면 반복해서 같은 실패를 쌓지 않는다
        if call == 1 and not r['ok']:
            break
    sampler.stop.set(); sampler.join(2)
    emit({'kind': 'end', 'calls': call, 'max_rss_gib': round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1048576, 3),
          'min_avail_gib': round(min(x['avail_gib'] for x in sampler.rows), 3),
          'max_swap_used_gib': round(max(x['swap_used_gib'] for x in sampler.rows), 3),
          'start_swap_used_gib': round(sampler.rows[0]['swap_used_gib'], 3),
          'max_gpu_mem_mib': max((x.get('gpu_mem_mib', 0) for x in sampler.rows), default=0)})
    out.close()


if __name__ == '__main__':
    main()
