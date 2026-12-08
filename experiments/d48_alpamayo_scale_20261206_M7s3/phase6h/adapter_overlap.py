"""[d48/6h] 기존 LoRA adapter 사이의 가중치 겹침(CPU, 추론·학습 없음). 전문 adapter 결합 검토 자료.

원리
  - LoRA 가 원본에 더하는 변화는 ΔW = (alpha/rank)·B·A 이다(여기서는 alpha=rank 이므로 B·A).
  - 두 adapter 의 ΔW 를 층별로 펴서 내적하면 '같은 방향으로 바꾸는 정도'(cosine)가 나온다. 가중치를 더해 합치면
    두 변화가 그대로 더해지므로, cosine 과 크기 비는 결합 시 서로 키우거나 상쇄할 가능성의 거친 지표다.
  - ΔW 를 만들지 않고 <B1A1, B2A2> = tr((B1ᵀB2)(A2 A1ᵀ)) 로 계산해 메모리를 작게 쓴다.
  - 한계: 가중치 겹침은 출력(경로) 간섭을 증명하지 않는다. A 의 초기값은 seed 에 따라 다르다.
사용: (d45 env) CUDA_VISIBLE_DEVICES= python adapter_overlap.py <새 출력.json> [이름=경로 ...]
"""
import json
import sys

import torch
from safetensors.torch import load_file

torch.set_num_threads(4)


def pairs_of(state):
    return {k.split('.lora_A.')[0]: (state[k.replace('.lora_A.', '.lora_B.')].double(), state[k].double()) for k in state if '.lora_A.' in k}


def dot(x, y):
    (b1, a1), (b2, a2) = x, y
    return float(torch.trace((b1.T @ b2) @ (a2 @ a1.T)))


def main(out, *specs):
    names, adapters = [], {}
    for s in specs:
        n, p = s.split('=', 1)
        names.append(n)
        adapters[n] = pairs_of(load_file(p))
    layers = sorted(adapters[names[0]])
    norm = {n: sum(dot(adapters[n][k], adapters[n][k]) for k in layers) ** 0.5 for n in names}
    res = {'modules': len(layers), 'delta_frobenius_norm': {n: round(v, 4) for n, v in norm.items()}, 'cosine': {}}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            d = [dot(adapters[a][k], adapters[b][k]) for k in layers]
            per = [x / max((dot(adapters[a][k], adapters[a][k]) * dot(adapters[b][k], adapters[b][k])) ** 0.5, 1e-30) for x, k in zip(d, layers)]
            q = torch.quantile(torch.tensor(per, dtype=torch.float64), torch.tensor([0.1, 0.5, 0.9], dtype=torch.float64))
            res['cosine'][f'{a}~{b}'] = {'all': round(sum(d) / (norm[a] * norm[b]), 4), 'per_module_q10_50_90': [round(float(x), 4) for x in q]}
    with open(out, 'x') as f:
        json.dump(res, f, indent=1)
    print(json.dumps(res, indent=1))


main(*sys.argv[1:])
