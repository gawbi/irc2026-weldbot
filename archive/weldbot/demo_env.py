"""시연 환경 정의(config/demo.json): 어떤 받침(env) 위에서, 어떤 공작물만, 어떤 카메라로. UI·에이전트·CLI 가 공유."""
from __future__ import annotations

import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PATH = os.path.join(ROOT, "config", "demo.json")
_DEF = {"env": "table", "kinds": None, "default": "fillet", "cameras": None, "aliases": {}}


def load() -> dict:
    try:
        return {**_DEF, **json.load(open(PATH, encoding="utf-8"))}
    except Exception:
        return dict(_DEF)


def normalize_kind(kind: str | None) -> str | None:
    """사용자·LLM 이 쓴 말 → 공작물 종류(시연 환경 동의어 우선)."""
    if not kind:
        return kind
    k = str(kind).strip()
    al = load()["aliases"]
    return al.get(k, al.get(k.lower(), k))


def allowed(kind: str) -> bool:
    ks = load()["kinds"]
    return ks is None or kind in ks
