"""용접 후 검사: 정량(비드 점 ↔ 용접선) + VLM 육안 판정.

정량 지표(용접선 0.5 mm 간격 샘플 기준)
- coverage_pct     : 비드가 2 mm 이내로 덮은 용접선 길이 비율
- planned_cov_pct  : 계획(아크 ON 구간)이 덮어야 할 비율 — 단속 용접이면 100% 미만이 정상
- max_gap_mm       : 덮이지 않은 최장 구간(계획에 없던 끊김 탐지)
- lateral_mm       : 비드 점의 용접선 중심 거리(위빙 시 비드 반폭 정보)
- track_mm         : 비드 점의 계획 증착 경로 대비 편차(로봇 정확도) ← 판정 기준
판정: coverage 가 계획 대비 95% 이상, 계획 외 공백 < 3 mm, track 평균 < 1.0 mm → pass
VLM: 상단 영상(비드 오버레이)을 보고 연속성·위치를 서술형으로 판정(정량 판정의 교차 확인).
"""
from __future__ import annotations

import base64
import json
import re

import cv2
import httpx
import numpy as np

from .sim import bead_deviation

COVER_R = 0.002


def _seam_samples(seam_pts, step=0.0005):
    P = np.asarray(seam_pts, float)
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    ss = np.arange(0, s[-1] + 1e-9, step)
    return np.stack([np.interp(ss, s, P[:, k]) for k in range(3)], 1), step


def _covered(samples, pts):
    if len(pts) == 0:
        return np.zeros(len(samples), bool)
    pts = np.asarray(pts, float)
    out = np.zeros(len(samples), bool)
    for i in range(0, len(samples), 256):
        d = np.linalg.norm(samples[i:i + 256, None, :] - pts[None, :, :], axis=2)
        out[i:i + 256] = d.min(1) < COVER_R
    return out


def _max_gap(mask, step, closed=False):
    """덮이지 않은(False) 최장 연속 구간 길이. closed=True 면 시작/끝을 이어서 본다(안전 리뷰 L7)."""
    mask = np.asarray(mask, bool)
    if closed and len(mask) and not mask.all():
        k = int(np.argmax(mask)) if mask.any() else 0
        mask = np.roll(mask, -k)          # 덮인 점에서 시작하도록 회전 → 경계를 넘는 공백이 하나로 합쳐짐
    best = cur = 0
    for m in mask:
        cur = 0 if m else cur + 1
        best = max(best, cur)
    return best * step


def metrics(bead_pts, seam_pts, planned_pts=None):
    samples, step = _seam_samples(seam_pts)
    P0 = np.asarray(seam_pts, float)
    closed = len(P0) > 2 and np.linalg.norm(P0[0] - P0[-1]) < 1e-4
    cov = _covered(samples, bead_pts)
    res = {"n_points": int(len(bead_pts)), "seam_length_mm": round(len(samples) * step * 1000, 1),
           "coverage_pct": round(100 * float(cov.mean()), 1),
           "max_gap_mm": round(_max_gap(cov, step, closed) * 1000, 1)}
    if len(bead_pts):
        res["lateral_mm"] = bead_deviation(np.asarray(bead_pts), seam_pts)
    if planned_pts is not None and len(planned_pts) and len(bead_pts):
        # 계획 증착 경로 대비 편차: 위빙의 의도된 횡 이동은 오차가 아니다(E43 — 용접선 대비 거리로 판정하면 위빙이 FAIL)
        P = np.asarray(planned_pts, float)
        B = np.asarray(bead_pts, float)
        dmin = np.full(len(B), np.inf)
        for i in range(0, len(P), 512):
            dmin = np.minimum(dmin, np.linalg.norm(B[:, None, :] - P[None, i:i + 512, :], axis=2).min(1))
        res["track_mm"] = {"mean": round(float(dmin.mean()) * 1000, 2),
                           "p95": round(float(np.percentile(dmin, 95)) * 1000, 2),
                           "max": round(float(dmin.max()) * 1000, 2)}
    if planned_pts is not None and len(planned_pts):
        pcov = _covered(samples, planned_pts)
        res["planned_cov_pct"] = round(100 * float(pcov.mean()), 1)
        # 계획은 덮는데 실제 비드가 없는 구간 = 계획 외 끊김
        miss = pcov & ~cov
        res["unplanned_gap_mm"] = round(_max_gap(~miss, step, closed) * 1000, 1)   # miss 가 True 인 최장 연속 구간
    dev = res.get("track_mm", res.get("lateral_mm", {})).get("mean", 99)   # 계획 대비(있으면) 아니면 용접선 대비
    ok = (len(bead_pts) > 0 and dev < 1.0
          and res["coverage_pct"] >= 0.95 * res.get("planned_cov_pct", 100)
          and res.get("unplanned_gap_mm", 0) < 3.0)
    if res.get("planned_cov_pct", 100) < 5.0:
        # 계획 자체가 기준 용접선을 거의 안 덮음 = 인식·트윈 공작물 불일치(E55c: 피복 0%/계획 0% 가 pass 로 나옴)
        ok = False
        res["reason"] = "계획 경로가 기준 용접선을 덮지 않음 — 인식 결과와 트윈 공작물이 다름(재스캔·트윈 동기화 필요)"
    res["verdict"] = "pass" if ok else "fail"
    return res


VLM_PROMPT = """용접 후 상단에서 찍은 사진이다. 회색은 강판, 주황색 굵은 줄이 용접 비드다.
이번 작업의 계획: {expected}.
계획과 비교해 비드에 계획에 없던 끊김(빈 구간)이 있는지, 비드가 두 판의 경계선을 벗어났는지 판정해라.
JSON 으로만 답하라: {{"verdict": "pass" 또는 "fail", "continuity": "continuous|stitched|broken", "on_seam": true/false, "reason": "한 문장"}}"""


def vlm_inspect(img_rgb, url="http://127.0.0.1:8080/v1", model="weldbot-llm", timeout=60,
                expected="용접선 전체를 끊김 없이 연속 용접"):
    h, w = img_rgb.shape[:2]
    crop = img_rgb[int(h * 0.2):int(h * 0.8), int(w * 0.2):int(w * 0.8)]
    crop = cv2.resize(crop, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    ok, buf = cv2.imencode(".png", crop[:, :, ::-1])
    b64 = base64.b64encode(buf.tobytes()).decode()
    body = {"model": model, "temperature": 0.0, "max_tokens": 200,
            "messages": [{"role": "user", "content": [
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{b64}"}},
                {"type": "text", "text": VLM_PROMPT.format(expected=expected)}]}]}
    txt = httpx.post(url + "/chat/completions", json=body, timeout=timeout).json()["choices"][0]["message"]["content"]
    m = re.search(r"\{.*\}", txt, re.S)
    try:
        return json.loads(m.group(0)) if m else {"raw": txt[:200]}
    except Exception:
        return {"raw": txt[:200]}
