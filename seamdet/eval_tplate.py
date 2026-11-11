"""T판 용접선 YOLO 검증: 끝점 오차(px), 선에서 수직 거리, 키포인트별 가림 판정 정확도(실물/합성 나눠서).

  PYTHONPATH=outputs/yolo_runtime .venv/bin/python -m seamdet.eval_tplate --view top
"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from weldbot.seam_yolo import DEFAULT_WEIGHTS, SeamLineYolo  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--view", default="top")
    ap.add_argument("--weights", default=None)
    ap.add_argument("--data", default="datasets/tplate_yolo")
    a = ap.parse_args()
    weights = Path(a.weights or DEFAULT_WEIGHTS[a.view])
    m = SeamLineYolo(weights)
    n = m.n
    rows = {"real": [], "syn": []}
    for f in sorted((ROOT / a.data / a.view / "images/val").glob("*.jpg")):
        lab = (f.parent.parent.parent / "labels/val" / (f.stem + ".txt")).read_text().split()
        rgb = cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        d = m.predict(rgb)
        kind = "syn" if f.stem.startswith("syn_") else "real"
        if not lab:
            rows[kind].append({"neg": True, "fp": d["ok"]})
            continue
        k = np.asarray(lab[5:], float).reshape(-1, 3) * [w, h, 1]
        gt, vis = k[:n, :2], k[n:, 2] > 0
        if not d["ok"]:
            rows[kind].append({"miss": True})
            continue
        p = d["pts"]
        dirv = (gt[-1] - gt[0]) / np.linalg.norm(gt[-1] - gt[0])
        nrm = np.array([-dirv[1], dirv[0]])
        rows[kind].append({"end": float(max(np.linalg.norm(p[0] - gt[0]), np.linalg.norm(p[-1] - gt[-1]))),
                           "perp": float(np.abs((p - gt) @ nrm).max()),
                           "vis_ok": ((m.occlusion(d["vis"]) < 0.5) == vis).tolist(), "occ_gt": (~vis).tolist()})
    out = {}
    for kind, r in rows.items():
        pos = [x for x in r if "end" in x]
        if not r:
            continue
        ends, perps = np.array([x["end"] for x in pos]), np.array([x["perp"] for x in pos])
        ok, occ = np.concatenate([x["vis_ok"] for x in pos]), np.concatenate([x["occ_gt"] for x in pos])
        out[kind] = {"images": len(r), "missed": sum("miss" in x for x in r),
                     "end_px_median": round(float(np.median(ends)), 2), "end_px_p95": round(float(np.percentile(ends, 95)), 2),
                     "end_px_max": round(float(ends.max()), 2), "perp_px_p95": round(float(np.percentile(perps, 95)), 2),
                     "kpt_vis_acc": round(float(ok.mean()), 4),
                     "occluded_kpt_recall": round(float(ok[occ].mean()), 4) if occ.any() else None,
                     "visible_kpt_acc": round(float(ok[~occ].mean()), 4), "occluded_kpts": int(occ.sum())}
    print(json.dumps(out, indent=1, ensure_ascii=False))
    (weights.parent.parent / "eval_val.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
