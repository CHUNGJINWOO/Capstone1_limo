"""[d48] 학습 범위 A~F 공통 코드. d45lib(백본 prefix 캐시 + Action Expert)을 그대로 쓰고 학습 대상만 바꾼다.

A~D : self-attention q/k/v/o LoRA, rank 8/16/32/64
E   : attention q/k/v/o + MLP fc1/fc2 LoRA, rank 8
F   : Action Expert 전체(198.75 M) 학습. 가중치는 FP32 master, 계산은 BF16 autocast(공식 recipe 의 FP32 master·BF16 계산을 단일 GPU 로 옮김).
base checkpoint 는 읽기만 한다. F 의 결과는 별도 폴더의 독립 checkpoint 이다.
"""
import os
import sys
from pathlib import Path

import torch

ROOT = Path(__file__).resolve().parents[2]
D45 = ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/scripts'
sys.path.insert(0, str(D45))
import d45lib as L      # noqa: E402
import guard            # noqa: E402

BIG = ROOT / 'local_data/d48_alpamayo_scale_M7s3'
ATTN_PATTERN = L.LORA_PATTERN
MLP_PATTERN = r'expert\.layers\.\d+\.(self_attn\.(q_proj|k_proj|v_proj|o_proj)|mlp\.(fc1|fc2))'
CONFIGS = {'A': dict(kind='lora', rank=8, pattern=ATTN_PATTERN, tensors=224),
           'B': dict(kind='lora', rank=16, pattern=ATTN_PATTERN, tensors=224),
           'C': dict(kind='lora', rank=32, pattern=ATTN_PATTERN, tensors=224),
           'D': dict(kind='lora', rank=64, pattern=ATTN_PATTERN, tensors=224),
           'E': dict(kind='lora', rank=8, pattern=MLP_PATTERN, tensors=336),
           'F': dict(kind='full'),
           }


def build(name, seed=43):
    """(CachedExpert, 학습 파라미터 목록). LoRA 는 B=0 초기화라 학습 전 출력이 원본과 같다."""
    c = CONFIGS[name]
    expert = L.CachedExpert(os.environ['EDGE_ROBOTICS_MODEL'])
    if c['kind'] == 'lora':
        from peft import LoraConfig, inject_adapter_in_model
        torch.manual_seed(seed)
        inject_adapter_in_model(LoraConfig(r=c['rank'], lora_alpha=c['rank'], target_modules=c['pattern'], lora_dropout=0.0, bias='none'),
                                expert.expert)
        named = [(n, p) for n, p in expert.expert.named_parameters() if p.requires_grad]
        if len(named) != c['tensors'] or not all('lora_' in n for n, _ in named):
            raise RuntimeError(f'학습 대상이 예상과 다름: {len(named)}')
        for _, p in named:
            p.data = p.data.float()
        expert.expert.cuda()
    else:
        for _, p in expert.expert.named_parameters():
            p.data = p.data.float()
            p.requires_grad_(True)
        expert.expert.cuda()
        named = list(expert.expert.named_parameters())
    expert.full = c['kind'] == 'full'
    return expert, named


def velocity_ctx(expert):
    """F 는 FP32 가중치를 BF16 으로 계산한다. LoRA 구성은 d45 와 같은 경로(autocast 없음)."""
    return torch.autocast('cuda', dtype=torch.bfloat16, enabled=bool(getattr(expert, 'full', False)))


def state_to_save(expert, named):
    return {n: p.detach().cpu().contiguous() for n, p in named}
