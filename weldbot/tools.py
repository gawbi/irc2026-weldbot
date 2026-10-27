"""용접봉·토치(엔드이펙터) 프로파일 (E60).

계획기·IK 는 MuJoCo 모델의 `torch_tip` 사이트를 기준으로 풀기 때문에, 공구를 바꾸면 모델만 다시 만들면
IK·충돌 검사·시뮬 검증·중력 보상이 전부 자동으로 새 치수를 따른다(재학습 불필요). 학습 정책(ACT)은
관절각을 직접 내므로 공구 치수가 바뀌면 재학습(또는 DAgger 미세조정)이 필요하다 — E61 참고.
"""
from __future__ import annotations

import json
import os

from .scene import ROOT

TOOLS_PATH = os.path.join(ROOT, "config", "tools.json")


def load_tools() -> dict:
    return json.load(open(TOOLS_PATH, encoding="utf-8"))


def tool_names() -> list[str]:
    return list(load_tools()["tools"])


def get_tool(name: str | None = None) -> dict:
    """프로파일 dict(+name). name 이 없으면 tools.json 의 active."""
    js = load_tools()
    if name is None:                # 기본값 대체는 이름을 안 줬을 때만(빈 문자열 등은 오류)
        name = js.get("active") or "mock_torch"
    if name not in js["tools"]:
        raise KeyError(f"알 수 없는 공구 '{name}' (가능: {', '.join(js['tools'])})")
    return {"name": name, **js["tools"][name]}


def _save(js: dict):
    """원자적 저장(임시 파일 → rename): 쓰는 도중 죽어도 tools.json 이 깨지지 않게."""
    tmp = TOOLS_PATH + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(js, f, ensure_ascii=False, indent=1)
    os.replace(tmp, TOOLS_PATH)


def set_active(name: str):
    js = load_tools()
    if name not in js["tools"]:
        raise KeyError(name)
    js["active"] = name
    _save(js)


TYPE_DEFAULTS = {   # 종류별 기본 공정 조건(용접 표준): 피복아크 = 후진법·아크 길이≈봉 지름, MIG = 전진법 12 mm, TIG 필러 = 2 mm
    "smaw": lambda d_mm: {"standoff_mm": round(max(2.0, d_mm * 1.1), 1), "technique": "drag", "travel_angle_deg": 15.0},
    "mig": lambda d_mm: {"standoff_mm": 12.0, "technique": "push", "travel_angle_deg": 10.0},
    "tig": lambda d_mm: {"standoff_mm": 2.0, "technique": "push", "travel_angle_deg": 15.0},
    "mock": lambda d_mm: {"standoff_mm": 12.0, "technique": "push", "travel_angle_deg": 10.0},
}


def add_tool(name: str, label: str, tool_type: str, length_mm: float, diameter_mm: float, mass_g: float | None = None,
             overwrite: bool = False) -> dict:
    """새 용접봉/토치 프로파일 등록(실측 길이·지름). 길이 = 그리퍼 원점(손목 롤 축 위)에서 봉 끝까지."""
    import re
    if not re.fullmatch(r"[A-Za-z0-9_\-]{2,40}", name):
        raise ValueError("이름은 영문·숫자·_- 2~40자")
    if tool_type not in TYPE_DEFAULTS:
        raise ValueError(f"종류는 {', '.join(TYPE_DEFAULTS)}")
    if not 90 <= length_mm <= 300:
        raise ValueError("길이 90~300 mm(그리퍼 원점 기준)")
    if not 0.8 <= diameter_mm <= 20:
        raise ValueError("지름 0.8~20 mm")
    if mass_g is not None and not 1 <= mass_g <= 1000:
        raise ValueError("질량 1~1000 g(중력 보상·서보 부하)")
    js = load_tools()
    if name in js["tools"] and not overwrite:
        raise ValueError(f"이미 있는 이름 '{name}' — 다른 이름을 쓰거나 덮어쓰기 지정")
    L = length_mm / 1000
    mass = (mass_g / 1000) if mass_g is not None else round(7850 * 3.1416 * (diameter_mm / 2000) ** 2 * L * 1.15, 4)   # 강봉 + 피복 근사
    js["tools"][name] = {"label": label or name, "type": tool_type, "length": round(L, 4),
                         "radius": round(max(diameter_mm / 2000, 0.0015), 4), "mass": mass,
                         "rgba": [0.55, 0.5, 0.4, 1] if tool_type == "smaw" else [0.2, 0.2, 0.22, 1],
                         "defaults": TYPE_DEFAULTS[tool_type](diameter_mm), "user_added": True}
    _save(js)
    note = "권장 범위(≤170 mm)" if length_mm <= 170 else ("작업 영역이 줄어듦(E60: 200 mm 약 60%)" if length_mm <= 210 else "대부분의 배치에서 도달 불가(E60: 240 mm) — 받침대·짧게 물리기 검토")
    return {"name": name, **js["tools"][name], "length_note": note}
