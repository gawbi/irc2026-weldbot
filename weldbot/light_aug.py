"""학습용 영상 변형: 무작위 조명 차이 (11-13).

실행용 필터(weldbot/light_match.py)가 고치는 것과 같은 모양의 차이를 학습 영상에 매번 다르게 입힌다:
  화면 전체 밝기 배율 × 한쪽으로 기우는 밝기(한쪽만 어두움) × 위치별로 완만하게 변하는 배율 × 색(R, G, B)별 배율.
정답 행동은 그대로이므로 정책은 "이런 조명 차이는 무시한다"를 배운다. 영상의 위치·모양은 바꾸지 않는다.
카메라마다, 프레임마다 따로 뽑는다(lerobot 이 카메라 영상 하나씩 변형을 부른다).

크기는 11-12 실측에 맞췄다: 실행 필터가 구한 배율이 0.85~1.38(카메라 밝기 1단계 포함), 한쪽 커튼 −27%, 전체 −7%.

lerobot 은 torchvision.transforms.v2 에 있는 이름만 받으므로(lerobot/transforms/transforms.py), 학습 전에
register() 로 이 클래스를 v2 에 넣는다 — scripts/train_act_lightfield.py 가 그렇게 한 뒤 lerobot-train 을 부른다.

    "lightfield": {"weight": 3.0, "type": "LightField", "kwargs": {}}      # scripts/remote_act/aug_lightfield.json
"""
from __future__ import annotations

import math
from typing import Any

import torch
from torchvision import tv_tensors
from torchvision.transforms.v2 import Transform
from torchvision.transforms.v2._utils import query_size


class LightField(Transform):
    """gain: 최종 밝기 배율의 한계, level: 화면 전체 배율, tilt: 한쪽으로 기우는 정도(가장자리에서 ±tilt 까지),
    ripple: 위치별 잔물결의 표준편차(로그), cells: 화면 가로를 몇 칸으로 나눈 격자에서 잔물결을 만들지,
    color: 색 채널별 배율. 하얗게 날아간 곳(레이저 점 등, 최대 채널 235 이상)은 어둡게 하지 않는다 —
    실제로 조명이 어두워져도 그런 곳은 그대로 하얗다."""

    def __init__(self, gain=(0.7, 1.4), level=(0.85, 1.2), tilt=0.2, ripple=0.06, cells=4, color=(0.92, 1.08)):
        super().__init__()
        self.gain = (float(gain[0]), float(gain[1]))
        self.level = (float(level[0]), float(level[1]))
        self.color = (float(color[0]), float(color[1]))
        self.tilt, self.ripple, self.cells = float(tilt), float(ripple), int(cells)
        if not (0 < self.gain[0] <= 1 <= self.gain[1] and 0 < self.level[0] <= self.level[1] and self.cells >= 1):
            raise ValueError(f"LightField 범위가 잘못됨: gain={gain} level={level} cells={cells}")

    def field(self, height: int, width: int) -> torch.Tensor:
        """(1, H, W) 밝기 배율."""
        level = math.exp(torch.empty(1).uniform_(math.log(self.level[0]), math.log(self.level[1])).item())
        # 한쪽으로 기우는 밝기: 무작위 방향, 화면 가장자리에서 ±amp
        angle = torch.empty(1).uniform_(0, 2 * math.pi).item()
        amp = torch.empty(1).uniform_(0, self.tilt).item()
        ys = torch.linspace(-1, 1, height).view(height, 1)
        xs = torch.linspace(-1, 1, width).view(1, width)
        ramp = 1.0 + amp * (math.cos(angle) * xs + math.sin(angle) * ys) / (abs(math.cos(angle)) + abs(math.sin(angle)))
        # 위치별 잔물결: 성긴 격자의 로그 배율을 부드럽게 늘림
        gw, gh = self.cells + 1, max(2, round(self.cells * height / width) + 1)
        coarse = (torch.randn(1, 1, gh, gw) * self.ripple).clamp(-3 * self.ripple, 3 * self.ripple)
        ripple = torch.nn.functional.interpolate(coarse, size=(height, width), mode="bicubic", align_corners=True)[0].exp()
        return (level * ramp * ripple).clamp(*self.gain)

    def make_params(self, flat_inputs: list[Any]) -> dict[str, Any]:
        height, width = query_size(flat_inputs)
        color = torch.empty(3, 1, 1).uniform_(self.color[0], self.color[1])
        return {"gain": self.field(height, width), "color": color}

    def transform(self, inpt: Any, params: dict[str, Any]) -> Any:
        if not isinstance(inpt, torch.Tensor) or inpt.ndim < 3:
            return inpt
        gain = params["gain"].to(inpt.device)
        if inpt.shape[-3] == 3:
            gain = gain * params["color"].to(inpt.device)
        full = 255.0 if inpt.dtype == torch.uint8 else 1.0
        img = inpt.float()
        blown = ((img.amax(-3, keepdim=True) / full - 235 / 255) / (20 / 255)).clamp_(0, 1)  # 0 = 보통, 1 = 날아간 곳
        gain = gain + blown * (gain.clamp(min=1.0) - gain)
        out = img * gain
        out = out.round_().clamp_(0, 255).to(torch.uint8) if inpt.dtype == torch.uint8 else out.clamp_(0, 1).to(inpt.dtype)
        return tv_tensors.wrap(out, like=inpt) if isinstance(inpt, tv_tensors.TVTensor) else out


def register():
    """lerobot 의 make_transform_from_config 가 'LightField' 를 찾을 수 있게 torchvision v2 에 넣는다."""
    import torchvision.transforms.v2 as v2
    v2.LightField = LightField
    return LightField
