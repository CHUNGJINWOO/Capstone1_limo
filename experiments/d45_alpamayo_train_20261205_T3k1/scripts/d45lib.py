"""[d45] 관측 prefix 캐시 + Action Expert LoRA 학습의 공통 코드.

알고리즘 원리 (공식 코드 alpamayo2_edge_robotics 43ad0a2, SFT recipe 9ecef4e 기준)
  1. 관측(영상 이력 + 명령)은 백본(vision + projector + Cosmos3-Edge LM 28층)을 한 번 통과한다.
     Action Expert가 백본에서 읽는 것은 '이미지 특징'이 아니라 모든 층의 attention Key/Value
     (회전 위치 인코딩 적용 후) 이다. 층마다 K, V 각각 [L, 8 head, 128], L = 프롬프트 토큰 수.
     추가로 웨이포인트 토큰의 위치를 정하는 next_position(마지막 프롬프트 토큰의 위치 + 1)이 필요하다.
  2. 백본은 Expert를 보지 않으므로, 백본을 동결하면 위 값은 학습 중 변하지 않는다 -> 미리 계산해 저장.
  3. 학습 손실(flow matching, 공식 trainable.py와 동일):
        target = (waypoints - mean_e) / std_e                 [8,3]  (m, m, rad -> 정규화)
        t = 0.999 - 0.999*s,  s ~ Beta(1.5, 1)                 (0=잡음, 1=정답)
        x_t = t*target + (1-t)*noise
        loss = mean( (v_theta(x_t, t | prefix) - (target - noise))^2 )   (FP32)
  4. 학습 대상은 Expert 28층 self-attention의 q/k/v/o에 붙인 LoRA(PEFT)뿐이다.
     백본과 Expert 원본 가중치는 동결한다. 8 GB GPU에는 Expert(BF16 약 0.4 GB) + LoRA + 샘플 1개의
     prefix만 올라간다.

좌표/단위: waypoints[k] = [전방 m, 왼쪽 m, yaw rad(왼쪽 +)], 현재 프레임의 몸체 좌표. indoor에서
8점은 '이동 단계'이며 시간이 아니다.
"""
import hashlib
import json
import math
import os
from pathlib import Path

import torch
from alpamayo2_edge_robotics.config import Alpamayo2EdgeRoboticsConfig
from alpamayo2_edge_robotics.models.alpamayo2_edge_robotics import Alpamayo2EdgeRobotics
from alpamayo2_edge_robotics.models.expert import ActionExpert, ActionInputs
from alpamayo2_edge_robotics.models.joint_attention import PrefixCache
from alpamayo2edge_robotics_sft.models.trainable import CONDITIONING_KEYS, PROMPT_KEYS, TrainableAlpamayo2EdgeRobotics
from safetensors import safe_open
from safetensors.torch import load_file, save_file

MODEL_REVISION = '633166207f038c0f2f986b98bb2237e081f07c0d'
CODE_COMMIT = '43ad0a2734b3ffdf848ef3bb41ceb26019d3aaf8'
RECIPE_COMMIT = '9ecef4e7cab2dbf8bd208a856f03ef329c7fb009'
ATTN = 'sdpa'
LAYERS = 28
# ActionExpert 안에서의 모듈 이름. action_out_proj 등 다른 모듈은 걸리지 않는다.
LORA_PATTERN = r'expert\.layers\.\d+\.self_attn\.(q_proj|k_proj|v_proj|o_proj)'


def tensor_sha(t):
    t = t.detach().cpu().contiguous()
    return hashlib.sha256(t.view(torch.uint8).numpy().tobytes() if t.dtype != torch.bool else t.numpy().tobytes()).hexdigest()


def state_digest(module, skip=('lora_',)):
    """동결 가중치 불변 확인용: LoRA를 제외한 모든 파라미터의 이름·내용을 합친 SHA-256."""
    h = hashlib.sha256()
    for name, p in sorted(module.named_parameters()):
        if any(s in name for s in skip):
            continue
        h.update(name.replace('.base_layer', '').encode())
        h.update(p.detach().cpu().contiguous().view(torch.uint8).numpy().tobytes())
    return h.hexdigest()


# ---------------------------------------------------------------- 관측 prefix 캐시
@torch.no_grad()
def encode_to_item(model, batch):
    """공식 _encode_observation을 그대로 호출해 B=1 prefix를 캐시 항목(CPU 텐서)으로 만든다.

    kv: [28층, 2(K,V), L, 8, 128] BF16.  L은 padding을 뺀 실제 토큰 수.
    no_grad를 쓴다(inference_mode 텐서는 이후 autograd에서 사용할 수 없다).
    """
    device = next(model.parameters()).device
    inputs = {k: batch[k].to(device) for k in PROMPT_KEYS}
    if inputs['input_ids'].shape[0] != 1:
        raise ValueError('캐시는 샘플 1개 단위로 만든다')
    prefix, next_position = model._encode_observation(inputs)
    kv = torch.stack([torch.stack([k, v]) for k, v in prefix.keys_values]).cpu()
    item = {'kv': kv, 'next_position': next_position.cpu()}
    for k in CONDITIONING_KEYS:
        item[k] = batch[k].cpu().contiguous()
    if 'waypoints' in batch:
        item['waypoints'] = batch['waypoints'].cpu().float().contiguous()
    meta = {'model_revision': MODEL_REVISION, 'code_commit': CODE_COMMIT, 'recipe_commit': RECIPE_COMMIT, 'attn': ATTN,
            'dtype': str(kv.dtype), 'tokens': kv.shape[2], 'input_ids_sha256': tensor_sha(batch['input_ids']),
            'pixel_values_sha256': tensor_sha(batch['pixel_values']), 'image_grid_thw': batch['image_grid_thw'].tolist()}
    return item, meta


def save_item(path, item, meta):
    path = Path(path)
    tmp = path.with_suffix('.part')
    save_file(item, str(tmp), metadata={'meta': json.dumps(meta, ensure_ascii=False)})
    os.replace(tmp, path)


def load_item(path, check=True):
    """캐시 1개를 읽는다. 모델/코드 리비전이 다르면 사용을 거부한다."""
    item = load_file(str(path))
    with safe_open(str(path), framework='pt') as f:
        meta = json.loads(f.metadata()['meta'])
    if check and (meta['model_revision'], meta['code_commit'], meta['attn']) != (MODEL_REVISION, CODE_COMMIT, ATTN):
        raise ValueError(f'{path}: 다른 모델/코드/backend의 캐시')
    return item, meta


def collate_items(items, device):
    """캐시 항목 B개를 공식 packed 배치 형식(행을 padding 없이 이어 붙임)으로 합친다."""
    lengths = [it['kv'].shape[2] for it in items]
    cu = torch.tensor([0] + lengths, dtype=torch.int32).cumsum(0).to(torch.int32)
    keys_values = []
    stacked = torch.cat([it['kv'] for it in items], dim=2).to(device, non_blocking=True)
    for layer in range(LAYERS):
        keys_values.append((stacked[layer, 0], stacked[layer, 1]))
    prefix = PrefixCache(keys_values, cu.to(device))
    next_position = torch.cat([it['next_position'] for it in items]).to(device)
    action_inputs = ActionInputs(**{k: torch.cat([it[k] for it in items]).to(device) for k in CONDITIONING_KEYS})
    waypoints = torch.cat([it['waypoints'] for it in items]).to(device) if 'waypoints' in items[0] else None
    return prefix, next_position, action_inputs, waypoints


# ---------------------------------------------------------------- Expert 단독 모델
class CachedExpert(torch.nn.Module):
    """백본 없이 Action Expert만 올린 모델. 속도장 계산은 공식 _velocity 코드를 그대로 빌려 쓴다."""

    attention_kernel = ATTN
    _velocity = Alpamayo2EdgeRobotics._velocity

    def __init__(self, checkpoint, device='cuda'):
        super().__init__()
        checkpoint = Path(checkpoint)
        self.config = Alpamayo2EdgeRoboticsConfig.from_pretrained(str(checkpoint))
        self.config.set_dtype(torch.bfloat16)
        self.config.expert_config._attn_implementation = ATTN
        self.expert = ActionExpert(self.config)
        weights = json.loads((checkpoint / 'model.safetensors.index.json').read_text())['weight_map']
        state = {}
        for shard in sorted(set(weights.values())):
            with safe_open(str(checkpoint / shard), framework='pt') as f:
                for key, where in weights.items():
                    if where == shard and key.startswith('expert.'):
                        state[key[len('expert.'):]] = f.get_tensor(key)
        self.expert.load_state_dict(state, strict=True)       # 누락·잉여 키가 있으면 실패
        # 모듈 전체를 .to(bf16)하지 않는다: 회전 위치 주파수(buffer)는 FP32로 남아야 공식 경로와 같다.
        self.expert.to(device)
        self.requires_grad_(False)

    def loss(self, prefix, next_position, action_inputs, waypoints, flow_time, noise):
        """공식 TrainableAlpamayo2EdgeRobotics.forward의 손실 부분(백본 호출만 캐시로 대체). 행별 loss [B]."""
        action_inputs.validate(self.config)
        mean = torch.tensor(self.config.action_mean, dtype=torch.float32, device=waypoints.device)
        std = torch.tensor(self.config.action_std, dtype=torch.float32, device=waypoints.device)
        mean, std = mean[action_inputs.embodiment_id][:, None, :], std[action_inputs.embodiment_id][:, None, :]
        target = (waypoints.float() - mean) / std
        noisy = flow_time * target + (1.0 - flow_time) * noise
        velocity = self._velocity(noisy, flow_time, action_inputs, prefix, next_position)
        return ((velocity.float() - (target - noise)) ** 2).mean(dim=(1, 2))

    @torch.no_grad()
    def sample(self, prefix, next_position, action_inputs, seed, temperature=1.0):
        """공식 sample_actions와 같은 Euler 10 step. 초기 잡음은 같은 device의 seed로 만든다. [B,8,3]."""
        device = next_position.device
        generator = torch.Generator(device=device).manual_seed(seed)
        batch = next_position.shape[0]
        actions = temperature * torch.randn((batch, self.config.action_horizon, 3), generator=generator, device=device)
        times = torch.linspace(0.0, 1.0, self.config.num_inference_steps + 1, device=device)
        for step in range(self.config.num_inference_steps):
            t = torch.full((batch, 1, 1), times[step], device=device, dtype=actions.dtype)
            actions = actions + (times[step + 1] - times[step]) * self._velocity(actions, t, action_inputs, prefix, next_position)
        return self.expert.denormalize(actions, action_inputs.embodiment_id)


def draw_flow(target_like, generator=None):
    """공식 draw_flow와 같은 분포. generator를 주면(평가용) 같은 값을 재현한다."""
    if generator is None:
        return TrainableAlpamayo2EdgeRobotics.draw_flow(target_like)
    # Beta(1.5,1)의 CDF는 x^1.5 이므로 s = u^(1/1.5)
    u = torch.rand(target_like.shape[0], generator=generator)
    t = 0.999 - 0.999 * u ** (1 / 1.5)
    noise = torch.randn(target_like.shape, generator=generator)
    return t.reshape(-1, 1, 1).to(target_like.device), noise.to(target_like.device)


# ---------------------------------------------------------------- LoRA
def add_lora(expert_module, rank=8, alpha=8, seed=0):
    """PEFT의 저수준 주입(inject_adapter_in_model)으로 q/k/v/o에 LoRA를 붙인다.

    LoRA: y = W x + (alpha/rank) * B (A x).  B=0 초기화라서 학습 전 출력은 원본과 같다.
    A: [rank, in], B: [out, rank] 는 FP32(원본은 BF16 동결).
    """
    from peft import LoraConfig, inject_adapter_in_model

    torch.manual_seed(seed)
    config = LoraConfig(r=rank, lora_alpha=alpha, target_modules=LORA_PATTERN, lora_dropout=0.0, bias='none')
    inject_adapter_in_model(config, expert_module)
    names = [n for n, p in expert_module.named_parameters() if p.requires_grad]
    if len(names) != LAYERS * 4 * 2 or not all('lora_' in n for n in names):
        raise RuntimeError(f'학습 대상이 예상과 다름: {len(names)}개')
    for _, p in expert_module.named_parameters():
        if p.requires_grad:
            p.data = p.data.float()
    return names


def lora_state(expert_module):
    return {n: p.detach().cpu().clone().contiguous() for n, p in expert_module.named_parameters() if 'lora_' in n}


def save_adapter(path, expert_module, info):
    """LoRA 텐서만 저장한다. 공식 로더가 거부하지 않도록 base checkpoint 폴더에는 저장하지 않는다."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    info = dict(info, model_revision=MODEL_REVISION, code_commit=CODE_COMMIT, lora_pattern=LORA_PATTERN)
    tmp = path.with_suffix('.part')
    save_file(lora_state(expert_module), str(tmp), metadata={'info': json.dumps(info, ensure_ascii=False)})
    os.replace(tmp, path)


def load_adapter(expert_module, path):
    state = load_file(str(path))
    with safe_open(str(path), framework='pt') as f:
        info = json.loads(f.metadata()['info'])
    if info['model_revision'] != MODEL_REVISION:
        raise ValueError('다른 base 모델용 adapter')
    params = {n: p for n, p in expert_module.named_parameters() if 'lora_' in n}
    if set(params) != set(state):
        raise ValueError('adapter 텐서 이름이 모델과 다름')
    with torch.no_grad():
        for n, p in params.items():
            p.copy_(state[n].to(p.device, p.dtype))
    return info


# ---------------------------------------------------------------- 경로 지표
def path_metrics(w, label=None):
    """w: [8,3] 목록. 길이, 끝점, 끝 yaw, 라벨 대비 ADE/FDE(이동 단계별 위치 오차, 시간 아님)."""
    pts = [(0.0, 0.0)] + [(p[0], p[1]) for p in w]
    out = {'length_m': sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)),
           'end': [w[-1][0], w[-1][1]], 'end_yaw_deg': math.degrees(w[-1][2])}
    if label is not None:
        err = [math.dist(p[:2], q[:2]) for p, q in zip(w, label)]
        out['ade_m'] = sum(err) / len(err)
        out['fde_m'] = err[-1]
        out['yaw_err_end_deg'] = abs(math.degrees(math.remainder(w[-1][2] - label[-1][2], 2 * math.pi)))
    return out


def direction_of(w):
    """예측 경로의 방향 분류(명령 일치 판정용). 기준: 끝 yaw ±30°, 그 외 직진은 전진 0.5 m 이상."""
    yaw = math.degrees(w[-1][2])
    if yaw > 30:
        return 'left'
    if yaw < -30:
        return 'right'
    return 'straight' if w[-1][0] > 0.5 else 'stop_or_other'
