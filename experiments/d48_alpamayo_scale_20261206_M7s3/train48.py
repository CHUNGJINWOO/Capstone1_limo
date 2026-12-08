"""[d48] Phase 9·10: 학습 범위(A~F)·데이터(기존/개선)·보존 손실을 바꿔 학습한다. 손실은 d45 와 같은 공식 flow matching.

공정 비교: 모든 run 은 같은 update 수 × accum 4 (= 같은 표본 노출 수), 같은 seed 순열 규칙, 같은 warmup·cosine.
데이터: --train 캐시폴더[:마지막행추가복제수]  여러 번 줄 수 있다. 복제는 'episode 가 실제 정지에서 끝나는' 묶음에만 준다
        (공식 last_row_extra_copies=5). 창(window) 묶음의 끝은 정지가 아니므로 0.
보존(Phase 10): --preserve 폴더 를 주면 update 마다 micro 1개를 원본(B0) 교사의 속도장 모사에 쓴다.
        손실 = flow(정답) 평균 3개 + weight × ||v_학생 - v_원본||² 1개. 교사 표본은 원본이 명령대로 행동한 것만(build_preserve.py).
사용: (d45 env) python train48.py --config F --lr 4e-5 --run <새 폴더 이름> --train DIR [--train DIR:5] --val DIR --steps 1000
"""
import argparse
import hashlib
import json
import math
import os
import resource
import sys
import time
from pathlib import Path

import torch
from safetensors.torch import load_file, save_file

import d48lib as K
from d48lib import L, guard

CAP_EPOCH = 1796511600.0          # 2026-12-06 08:00 KST (Claude-06 이 정한 이번 연구의 실행 상한)


def entries(spec):
    folder, _, copies = spec.partition(':')
    folder = Path(folder).resolve()
    rows = [json.loads(x) for x in (folder / 'index.jsonl').read_text().splitlines()]
    out = [str(folder / f"{r['id']}.safetensors") for r in rows]
    extra = int(copies or 0)
    if extra:
        last = {}
        for r in rows:
            episode, _, row = r['id'].rpartition('_r')
            if episode not in last or int(row) > last[episode][0]:
                last[episode] = (int(row), str(folder / f"{r['id']}.safetensors"))
        out += [path for _, path in last.values() for _ in range(extra)]
    return out


@torch.no_grad()
def fixed_loss(expert, paths, draws=2):
    """표본마다 고정한 (t, noise)의 flow loss 평균(run 사이 비교 가능)."""
    values = []
    for path in paths:
        item, _ = L.load_item(path)
        prefix, nxt, inputs, way = L.collate_items([item], 'cuda')
        generator = torch.Generator().manual_seed(int(hashlib.sha256(Path(path).stem.encode()).hexdigest()[:8], 16))
        for _ in range(draws):
            t, noise = L.draw_flow(way.cpu(), generator)
            with K.velocity_ctx(expert):
                values.append(expert.loss(prefix, nxt, inputs, way, t.cuda(), noise.cuda()).item())
    return sum(values) / len(values)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', required=True, choices=list(K.CONFIGS))
    ap.add_argument('--run', required=True)
    ap.add_argument('--train', action='append', required=True)
    ap.add_argument('--val', action='append', default=[])
    ap.add_argument('--preserve')
    ap.add_argument('--preserve-weight', type=float, default=1.0)
    ap.add_argument('--steps', type=int, default=1000)
    ap.add_argument('--accum', type=int, default=4)
    ap.add_argument('--lr', type=float, required=True)
    ap.add_argument('--warmup', type=int, default=10)
    ap.add_argument('--weight-decay', type=float, default=0.01)
    ap.add_argument('--seed', type=int, default=43)
    ap.add_argument('--every', type=int, default=250)
    a = ap.parse_args()

    guard.DEADLINE = CAP_EPOCH
    run = Path(__file__).resolve().parent / 'runs/train' / a.run
    store = K.BIG / 'adapters' / a.run
    run.mkdir(parents=True)                      # 있으면 실패: 기존 run 을 덮어쓰지 않는다
    store.mkdir(parents=True)
    log = (run / 'log.jsonl').open('x')

    def emit(record):
        log.write(json.dumps(record) + '\n')
        log.flush()

    guard.check()
    data = [p for spec in a.train for p in entries(spec)]
    val = {Path(v).name: [str(Path(v) / f"{json.loads(x)['id']}.safetensors") for x in (Path(v) / 'index.jsonl').read_text().splitlines()]
           for v in a.val}
    keep = []
    if a.preserve:
        keep = [json.loads(x) for x in (Path(a.preserve) / 'targets.jsonl').read_text().splitlines()]
    began_all = time.monotonic()
    expert, named = K.build(a.config, seed=a.seed)
    params = [p for _, p in named]
    full = K.CONFIGS[a.config]['kind'] == 'full'
    frozen = None if full else L.state_digest(expert)
    teacher = None
    if keep:
        teacher = L.CachedExpert(os.environ['EDGE_ROBOTICS_MODEL'])
    optimizer = torch.optim.AdamW(params, lr=a.lr, betas=(0.9, 0.95), eps=1e-8, weight_decay=a.weight_decay)
    generator = torch.Generator().manual_seed(a.seed)
    emit({'kind': 'start', 'epoch': time.time(), 'args': vars(a), 'samples_with_copies': len(data), 'unique_samples': len(set(data)),
          'trainable_params': sum(p.numel() for p in params), 'preserve_samples': len(keep),
          'data_sha256': hashlib.sha256('\n'.join(data).encode()).hexdigest()})
    order_cache = {}

    def sample(position):
        epoch, offset = divmod(position, len(data))
        if epoch not in order_cache:
            order_cache[epoch] = torch.randperm(len(data), generator=torch.Generator().manual_seed(a.seed * 1000 + epoch)).tolist()
        return data[order_cache[epoch][offset]]

    def save(step, reason, final):
        weights = K.state_to_save(expert, named)
        info = {'config': a.config, 'spec': K.CONFIGS[a.config], 'step': step, 'reason': reason, 'args': vars(a),
                'model_revision': L.MODEL_REVISION, 'code_commit': L.CODE_COMMIT}
        path = store / f'weights_step{step:05d}.safetensors'
        save_file(weights, str(path) + '.part', metadata={'info': json.dumps(info)})
        os.replace(str(path) + '.part', path)
        if final:
            torch.save({'step': step, 'optimizer': optimizer.state_dict(), 'generator': generator.get_state()}, store / f'optimizer_step{step:05d}.pt')
        emit({'kind': 'checkpoint', 'step': step, 'reason': reason, 'path': str(path)})

    def validate(step):
        t = time.monotonic()
        record = {'kind': 'eval', 'step': step, **{f'loss_{k}': round(fixed_loss(expert, v), 5) for k, v in val.items()},
                  'loss_train_probe': round(fixed_loss(expert, sorted(set(data))[::max(1, len(set(data)) // 48)][:48]), 5)}
        record['eval_s'] = round(time.monotonic() - t, 1)
        emit(record)
        print(json.dumps(record), flush=True)

    validate(0)
    step, reason, began = 0, 'COMPLETED', time.monotonic()
    torch.cuda.reset_peak_memory_stats()
    try:
        while step < a.steps:
            if step % 10 == 0:
                guard.check()
            lr = a.lr * min(1.0, (step + 1) / a.warmup)
            if step >= a.warmup:
                lr = a.lr * (0.1 + 0.45 * (1 + math.cos(math.pi * (step - a.warmup) / max(1, a.steps - a.warmup))))
            for group in optimizer.param_groups:
                group['lr'] = lr
            optimizer.zero_grad(set_to_none=True)
            total, kept = 0.0, 0.0
            flows = a.accum - 1 if keep else a.accum
            for micro in range(flows):
                item, _ = L.load_item(sample(step * flows + micro))
                prefix, nxt, inputs, way = L.collate_items([item], 'cuda')
                t, noise = L.draw_flow(way.cpu(), generator)
                with K.velocity_ctx(expert):
                    loss = expert.loss(prefix, nxt, inputs, way, t.cuda(), noise.cuda()).mean()
                if not torch.isfinite(loss):
                    raise guard.StopRun(f'NONFINITE_LOSS step {step}')
                (loss / flows).backward()
                total += loss.item() / flows
                del prefix, item
            if keep:
                row = keep[int(torch.randint(len(keep), (1,), generator=generator))]
                item, _ = L.load_item(row['cache'])
                prefix, nxt, inputs, _ = L.collate_items([item], 'cuda')
                mean = torch.tensor(expert.config.action_mean, device='cuda')[inputs.embodiment_id][:, None, :]
                std = torch.tensor(expert.config.action_std, device='cuda')[inputs.embodiment_id][:, None, :]
                clean = (torch.tensor(row['waypoints'], device='cuda')[None] - mean) / std       # 검증된 원본 출력
                t, noise = L.draw_flow(clean.cpu(), generator)
                t, noise = t.cuda(), noise.cuda()
                noisy = t * clean + (1 - t) * noise
                with torch.no_grad():
                    target = teacher._velocity(noisy, t, inputs, prefix, nxt).float()
                with K.velocity_ctx(expert):
                    student = expert._velocity(noisy, t, inputs, prefix, nxt)
                loss = ((student.float() - target) ** 2).mean()
                (a.preserve_weight * loss).backward()
                kept = loss.item()
                del prefix, item
            norm = torch.nn.utils.clip_grad_norm_(params, 1.0).item()
            if not math.isfinite(norm):
                raise guard.StopRun(f'NONFINITE_GRAD step {step}')
            optimizer.step()
            step += 1
            record = {'kind': 'train', 'step': step, 'loss': round(total, 5), 'preserve_loss': round(kept, 6), 'grad_norm': round(norm, 4), 'lr': lr}
            if step % 50 == 0 or step <= 2:
                record.update(guard.snapshot())
                record['peak_alloc_gib'] = round(torch.cuda.max_memory_allocated() / 1024**3, 3)
                record['train_s'] = round(time.monotonic() - began, 1)
            emit(record)
            if step % a.every == 0 or step == a.steps:
                validate(step)
                save(step, 'PERIODIC' if step < a.steps else 'COMPLETED', step == a.steps)
    except guard.StopRun as error:
        reason = str(error)
        save(step, reason, True)
    except torch.cuda.OutOfMemoryError as error:
        reason = f'CUDA_OOM {error}'[:300]
        emit({'kind': 'oom', 'step': step, 'error': reason})
    emit({'kind': 'end', 'step': step, 'reason': reason, 'wall_s': round(time.monotonic() - began_all, 1),
          'frozen_unchanged': None if full else L.state_digest(expert) == frozen,
          'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3),
          'peak_reserved_gib': round(torch.cuda.max_memory_reserved() / 1024**3, 3),
          'max_rss_gib': round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024**2, 2), 'resources': guard.snapshot()})
    print('end', a.run, step, reason, flush=True)
    sys.exit(0 if reason == 'COMPLETED' else 3)


if __name__ == '__main__':
    main()
