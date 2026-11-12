"""용접 시작 버튼: 상단 카메라를 YOLO(seam2b, T판 직선 / ㄱ자 V)로 먼저 보고, 판 종류에 맞는 ACT 정책을 고른다.

    from weldbot.plate_select import load_config, choose_plate
    cfg = load_config()                       # config/weld_policies.json
    pick = choose_plate(cfg)                  # {"plate": "tplate_seam", "conf": 0.97, "votes": {...}, ...}
    entry = cfg["plates"][pick["plate"]]      # {"policy": ..., "dataset": ..., "task": ...}

판정 규칙(룰 베이스는 이것뿐 — YOLO 자체는 클래스 2개를 한 번에 보고 가장 신뢰도 높은 1개를 낸다):
  - 상단 카메라 frames 장(기본 8장)을 YOLO에 넣는다(트래커 없이 장마다 새로 검출, 유지·래치 없음).
  - 판이 잡힌 장이 need 장 이상이고, 그 중 한 종류가 need 장 이상이며, 다른 종류는 한 장도 없고,
    그 종류의 신뢰도 중앙값이 min_conf 이상이어야 그 판으로 정한다.
  - 아니면 실행 거부(팔이 판을 가림 / 판이 없음 / 두 종류가 섞여 나옴 / 신뢰도 낮음) — 정책을 추측하지 않는다.
판정은 팔이 움직이기 전(시작 자세로 가기 전)에 한다.
"""
from __future__ import annotations

import json
from pathlib import Path
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config/weld_policies.json"
LABELS = {"tplate_seam": "T판 직선", "corner3_seam": "ㄱ자 코너"}


def load_config(path=CONFIG):
    cfg = json.loads(Path(path).read_text(encoding="utf-8"))
    cfg.setdefault("frames", 8)
    cfg.setdefault("need", 6)
    cfg.setdefault("min_conf", 0.8)
    return cfg


def save_config(cfg, path=CONFIG):
    Path(path).write_text(json.dumps(cfg, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")


def decide(dets, frames, need, min_conf):
    """dets: 장마다 seam_endpoint.SeamDetector.detect 결과. 순수 함수(테스트용)."""
    seen = [d for d in dets if d.get("ok") and d.get("plate")]
    votes = {}
    for d in seen:
        votes.setdefault(d["plate"], []).append(float(d["score"]))
    summary = {k: {"n": len(v), "conf": round(float(np.median(v)), 3)} for k, v in votes.items()}
    base = {"frames": frames, "seen": len(seen), "votes": summary}
    if len(seen) < need:
        return {**base, "plate": None,
                "reason": f"판을 {frames}장 중 {len(seen)}장에서만 찾음(필요 {need}장) — 팔이 판을 가리거나 판이 없음"}
    if len(votes) > 1:
        return {**base, "plate": None,
                "reason": "두 종류가 섞여 검출됨 " + ", ".join(f"{LABELS.get(k, k)} {v['n']}장" for k, v in summary.items())}
    plate, s = next(iter(summary.items()))
    if s["n"] < need or s["conf"] < min_conf:
        return {**base, "plate": None,
                "reason": f"{LABELS.get(plate, plate)} 신뢰도 {s['conf']:.2f} < {min_conf:.2f} — 판 위치·조명 확인"}
    return {**base, "plate": plate, "conf": s["conf"], "reason": None}


def choose_plate(cfg, log=print):
    from weldbot.seam_approach import TopCamera
    from weldbot.seam_endpoint import SeamDetector
    t0 = time.time()
    det = SeamDetector(conf=0.5)
    cam = TopCamera()
    try:
        det.detect(cam.frame())  # 첫 추론은 엔진 준비로 느림 — 결과는 버림
        dets = []
        for _ in range(cfg["frames"]):
            dets.append(det.detect(cam.frame()))
            time.sleep(0.05)
    finally:
        cam.close()
    out = decide(dets, cfg["frames"], cfg["need"], cfg["min_conf"])
    out["weights"] = str(det.weights)
    out["seconds"] = round(time.time() - t0, 2)
    return out
