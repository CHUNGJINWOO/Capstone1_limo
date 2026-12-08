"""[d45] 캐시된 관측 prefix로 Action Expert LoRA를 학습한다(Phase 3-C, 4).

- 표본 순서: epoch마다 seed+epoch 순열(공식 sampler와 같은 생각). 위치는 step에서 계산되므로 재개가 정확하다.
- flow time·noise: 학습 상태에 저장하는 CPU generator에서 뽑는다(재개 시 같은 값).
- 검증 손실: 샘플마다 고정한 (t, noise) 4쌍으로 계산해 step 사이 비교가 가능하다.
- 안전: guard.check()가 시간(06:30 KST)·RAM·온도·디스크·swap을 감시하고, 걸리면 checkpoint 저장 후 종료.
- 저장: adapter(LoRA만)와 재개 checkpoint(optimizer·generator·step 포함)를 따로, 원자적으로 쓴다.

사용 예:
  python train.py --train CACHE/train --val CACHE/val --run runs/overfit --adapter-dir DIR \
      --limit 8 --steps 150 --accum 1 --lr 3e-4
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

import d45lib as L
import guard


def read_index(folder):
    return [json.loads(x) for x in (Path(folder) / 'index.jsonl').read_text().splitlines()]


def load_set(folder, ids):
    return [L.load_item(Path(folder) / f'{i}.safetensors')[0] for i in ids]


@torch.no_grad()
def fixed_loss(expert, folder, ids, device='cuda', draws=4):
    """샘플별 고정 (t, noise)에서의 flow loss 평균. seed는 샘플 id에서 만든다."""
    values = []
    for sid in ids:
        item, _ = L.load_item(Path(folder) / f'{sid}.safetensors')
        prefix, next_position, action_inputs, waypoints = L.collate_items([item], device)
        seed = int(hashlib.sha256(sid.encode()).hexdigest()[:8], 16)
        generator = torch.Generator().manual_seed(seed)
        for _ in range(draws):
            t, noise = L.draw_flow(waypoints.cpu(), generator)
            values.append(expert.loss(prefix, next_position, action_inputs, waypoints, t.to(device), noise.to(device)).item())
    return sum(values) / len(values)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--train', required=True)
    ap.add_argument('--val')
    ap.add_argument('--run', required=True)
    ap.add_argument('--adapter-dir', required=True)
    ap.add_argument('--limit', type=int, default=0, help='앞의 N개 샘플만(과적합 시험)')
    ap.add_argument('--steps', type=int, required=True)
    ap.add_argument('--stop-after', type=int, default=0, help='이 step에서 checkpoint 저장 후 종료(재개 시험)')
    ap.add_argument('--accum', type=int, default=4)
    ap.add_argument('--batch', type=int, default=1)
    ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--warmup', type=int, default=10)
    ap.add_argument('--weight-decay', type=float, default=0.01)
    ap.add_argument('--rank', type=int, default=8)
    ap.add_argument('--seed', type=int, default=43)
    ap.add_argument('--eval-every', type=int, default=25)
    ap.add_argument('--save-every', type=int, default=50)
    ap.add_argument('--max-minutes', type=float, default=45)
    ap.add_argument('--resume')
    ap.add_argument('--deterministic', action='store_true', help='재개 시험용: 결정적 연산(SDPA math kernel)')
    a = ap.parse_args()

    run, adapters = Path(a.run), Path(a.adapter_dir)
    run.mkdir(parents=True, exist_ok=True)
    adapters.mkdir(parents=True, exist_ok=True)
    if (run / 'log.jsonl').exists() and not a.resume:
        sys.exit('기존 run을 덮어쓰지 않는다')
    log = (run / 'log.jsonl').open('a')

    def emit(record):
        log.write(json.dumps(record) + '\n')
        log.flush()

    if a.deterministic:        # CUBLAS_WORKSPACE_CONFIG=:4096:8 환경변수와 함께 쓴다
        torch.use_deterministic_algorithms(True)
        torch.backends.cuda.enable_flash_sdp(False)
        torch.backends.cuda.enable_mem_efficient_sdp(False)
    guard.check()
    index = read_index(a.train)
    ids = [r['id'] for r in index][:a.limit or None]
    val_ids = [r['id'] for r in read_index(a.val)] if a.val else []
    start = time.monotonic()
    expert = L.CachedExpert(os.environ['EDGE_ROBOTICS_MODEL'])
    base_digest = L.state_digest(expert)
    names = L.add_lora(expert.expert, rank=a.rank, alpha=a.rank, seed=a.seed)
    expert.expert.cuda()
    params = [p for p in expert.parameters() if p.requires_grad]
    trainable = sum(p.numel() for p in params)
    frozen = sum(p.numel() for p in expert.parameters() if not p.requires_grad)
    optimizer = torch.optim.AdamW(params, lr=a.lr, betas=(0.9, 0.95), eps=1e-8, weight_decay=a.weight_decay)
    generator = torch.Generator().manual_seed(a.seed)
    step = 0
    if a.resume:
        state = torch.load(a.resume, map_location='cpu', weights_only=True)
        for key in ('seed', 'accum', 'batch', 'lr', 'warmup', 'rank', 'steps', 'ids'):
            now = ids if key == 'ids' else getattr(a, key)
            if state['config'][key] != now:
                sys.exit(f'재개 설정이 다름: {key}')
        with torch.no_grad():
            for n, p in expert.expert.named_parameters():
                if 'lora_' in n:
                    p.copy_(state['lora'][n])
        optimizer.load_state_dict(state['optimizer'])
        generator.set_state(state['generator'])
        step = state['step']
    config = {k: getattr(a, k) for k in ('seed', 'accum', 'batch', 'lr', 'warmup', 'rank', 'steps', 'weight_decay', 'limit')}
    config['ids'] = ids
    emit({'kind': 'start', 'epoch': time.time(), 'config': config, 'train_samples': len(ids), 'val_samples': len(val_ids),
          'trainable_params': trainable, 'frozen_params_loaded': frozen, 'trainable_tensors': len(names),
          'base_digest': base_digest, 'load_s': round(time.monotonic() - start, 2), 'resume_step': step,
          'after_load_alloc_gib': round(torch.cuda.memory_allocated() / 1024**3, 3), 'resources': guard.snapshot()})

    def permutation(epoch):
        return torch.randperm(len(ids), generator=torch.Generator().manual_seed(a.seed * 1000 + epoch)).tolist()

    def sample_id(position):
        epoch, offset = divmod(position, len(ids))
        return ids[permutation(epoch)[offset]]

    def checkpoint(reason):
        payload = {'step': step, 'config': config, 'lora': L.lora_state(expert.expert), 'optimizer': optimizer.state_dict(),
                   'generator': generator.get_state()}
        path = adapters / f'resume_step{step:05d}.pt'
        torch.save(payload, str(path) + '.part')
        os.replace(str(path) + '.part', path)
        L.save_adapter(adapters / f'adapter_step{step:05d}.safetensors', expert.expert,
                       {'rank': a.rank, 'alpha': a.rank, 'step': step, 'reason': reason, 'config': {k: v for k, v in config.items() if k != 'ids'}})
        emit({'kind': 'checkpoint', 'step': step, 'reason': reason, 'path': str(path)})

    def validate():
        if val_ids:
            t = time.monotonic()
            train_probe = ids[:min(16, len(ids))]
            record = {'kind': 'eval', 'step': step, 'val_loss': fixed_loss(expert, a.val, val_ids),
                      'train_probe_loss': fixed_loss(expert, a.train, train_probe)}
            record['eval_s'] = round(time.monotonic() - t, 1)
        else:
            record = {'kind': 'eval', 'step': step, 'train_probe_loss': fixed_loss(expert, a.train, ids[:16])}
        emit(record)
        print(json.dumps(record), flush=True)

    if not a.resume:
        validate()                               # step 0 = 원본(B=0) 기준
    reason = 'COMPLETED'
    began = time.monotonic()
    target = a.stop_after or a.steps
    try:
        while step < target:
            if step % 5 == 0:
                guard.check()
                if time.monotonic() - began > a.max_minutes * 60:
                    reason = 'MAX_MINUTES'
                    break
            t0 = time.monotonic()
            torch.cuda.reset_peak_memory_stats()
            lr = a.lr * min(1.0, (step + 1) / a.warmup)
            if a.steps > a.warmup and step >= a.warmup:      # warmup 뒤 cosine으로 10%까지
                lr = a.lr * (0.1 + 0.45 * (1 + math.cos(math.pi * (step - a.warmup) / (a.steps - a.warmup))))
            for group in optimizer.param_groups:
                group['lr'] = lr
            optimizer.zero_grad(set_to_none=True)
            total, io_s, used = 0.0, 0.0, []
            for micro in range(a.accum):
                base = (step * a.accum + micro) * a.batch
                chosen = [sample_id(base + b) for b in range(a.batch)]
                ti = time.monotonic()
                items = load_set(a.train, chosen)
                prefix, next_position, action_inputs, waypoints = L.collate_items(items, 'cuda')
                io_s += time.monotonic() - ti
                t, noise = L.draw_flow(waypoints.cpu(), generator)
                loss = expert.loss(prefix, next_position, action_inputs, waypoints, t.cuda(), noise.cuda()).mean()
                if not torch.isfinite(loss):
                    raise guard.StopRun(f'NONFINITE_LOSS step {step}')
                (loss / a.accum).backward()
                total += loss.item() / a.accum
                used += chosen
                del prefix, items
            first = step < 2
            if first:
                grads = {n: p.grad for n, p in expert.expert.named_parameters() if p.requires_grad}
                report = {'kind': 'grad_check', 'step': step, 'missing': sum(g is None for g in grads.values()),
                          'nonfinite': sum(g is not None and not torch.isfinite(g).all().item() for g in grads.values()),
                          'A_nonzero': sum('lora_A' in n and g is not None and g.abs().max().item() > 0 for n, g in grads.items()),
                          'B_nonzero': sum('lora_B' in n and g is not None and g.abs().max().item() > 0 for n, g in grads.items()),
                          'frozen_with_grad': sum(p.grad is not None for p in expert.parameters() if not p.requires_grad)}
                before = L.lora_state(expert.expert)
            norm = torch.nn.utils.clip_grad_norm_(params, 1.0).item()
            if not math.isfinite(norm):
                raise guard.StopRun(f'NONFINITE_GRAD step {step}')
            optimizer.step()
            if first:
                after = L.lora_state(expert.expert)
                report['A_changed'] = sum('lora_A' in n and not torch.equal(before[n], after[n]) for n in after)
                report['B_changed'] = sum('lora_B' in n and not torch.equal(before[n], after[n]) for n in after)
                report['grad_norm'] = norm
                report['frozen_unchanged'] = L.state_digest(expert) == base_digest
                report['peak_alloc_gib'] = round(torch.cuda.max_memory_allocated() / 1024**3, 3)
                report['peak_reserved_gib'] = round(torch.cuda.max_memory_reserved() / 1024**3, 3)
                report['resources'] = guard.snapshot()
                report['max_rss_gib'] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024**2, 2)
                emit(report)
                print(json.dumps(report), flush=True)
            step += 1
            record = {'kind': 'train', 'step': step, 'loss': total, 'grad_norm': norm, 'lr': lr, 'step_s': round(time.monotonic() - t0, 4),
                      'io_s': round(io_s, 4), 'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3),
                      'alloc_gib': round(torch.cuda.memory_allocated() / 1024**3, 3), 'ids': used}
            if step % 10 == 0 or step <= 3:
                record['resources'] = guard.snapshot()
                record['max_rss_gib'] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024**2, 2)
            emit(record)
            if step % a.eval_every == 0 or step == target:
                validate()
            if step % a.save_every == 0 and step != target:
                checkpoint('PERIODIC')
    except guard.StopRun as error:
        reason = str(error)
    except torch.cuda.OutOfMemoryError as error:
        reason = f'CUDA_OOM {error}'[:300]
        torch.cuda.empty_cache()
    if a.stop_after and step == a.stop_after and reason == 'COMPLETED':
        reason = 'STOP_AFTER'
    checkpoint(reason)
    unchanged = L.state_digest(expert) == base_digest
    emit({'kind': 'end', 'step': step, 'reason': reason, 'frozen_unchanged': unchanged, 'wall_s': round(time.monotonic() - start, 1),
          'max_rss_gib': round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024**2, 2), 'resources': guard.snapshot()})
    print('end', step, reason, 'frozen_unchanged', unchanged, flush=True)


if __name__ == '__main__':
    main()
