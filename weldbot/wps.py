"""용접 절차(WPS) 표 조회·검증 (config/wps.json, 값마다 출처).

계획 조건 = WPS 기본값 → 공구 기본값 → 사람·LLM 지시 순으로 겹쳐 쓰고, 최종 조건이 WPS 허용 범위를 벗어나면
report.wps.deviations 에 남긴다(막지는 않음 — 로봇 손목 한계 등 이유가 있을 수 있으므로 LLM 이 이유를 설명).
참고: Kranendonk RinasWeld 'WPS 규칙으로 용접 조건 선택'(https://kranendonk.com/software/rinasweld/),
Hirebotics Beacon 'AI Suggestions good/better/best'(https://www.hirebotics.com/beacon).
"""
from __future__ import annotations

import json
import os

from .scene import ROOT

WPS_PATH = os.path.join(ROOT, "config", "wps.json")


def load() -> dict:
    return json.load(open(WPS_PATH, encoding="utf-8"))


def lookup(joint: str, tool_type: str | None, thickness_mm: float = 4.0) -> dict | None:
    js = load()
    proc = js["process_by_tool_type"].get(tool_type or "mock", "gmaw")
    joint = "fillet" if joint == "corner" else joint
    cands = [r for r in js["rows"] if r["process"] == proc and r["joint"] in (joint, "*")
             and r["thickness_mm"][0] <= thickness_mm <= r["thickness_mm"][1]]
    if not cands:
        return None
    r = sorted(cands, key=lambda r: r["joint"] == "*")[0]          # 이음 일치 행 우선
    return {**r, "source_list": [{"key": k, **js["sources"][k]} for k in r.get("sources", []) if k in js["sources"]]}


def defaults(row: dict | None) -> dict:
    return dict((row or {}).get("defaults", {}))


def check(row: dict | None, params) -> list[str]:
    """최종 조건(WeldParams)이 WPS 범위를 벗어난 항목."""
    if not row:
        return []
    out = []
    for k, (lo, hi) in row.get("ranges", {}).items():
        v = getattr(params, k, None)
        if v is None:
            continue
        if not lo - 1e-9 <= v <= hi + 1e-9:
            out.append(f"{k}={v:g} (WPS {lo:g}~{hi:g})")
    if row.get("technique") and params.technique not in row["technique"]:
        out.append(f"technique={params.technique} (WPS {'/'.join(row['technique'])})")
    return out


def summary(row: dict | None, params=None) -> dict | None:
    if not row:
        return None
    s = {"id": row["id"], "title": row["title"], "notes": row.get("notes", ""),
         "sources": [f"{x['title']} — {x['url']}" for x in row.get("source_list", [])]}
    if params is not None:
        s["deviations"] = check(row, params)
    return s
