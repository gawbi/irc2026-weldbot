"""T판 + corner3 통합 YOLO 검증(datasets/seam2_yolo/top/images/val): 판 구분, 상대 판 오검출, 끝·모서리 오차, 가림 판정.
같은 검증 사진에 예전 단일 모델 두 개(--old-tplate, --old-corner3)도 돌려 나란히 비교.

  PYTHONPATH=outputs/yolo_runtime .venv/bin/python -m seamdet.eval_seam2 --weights outputs/seamdet/seam2_top/weights/last.pt
"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from weldbot.seam_yolo import trackers  # noqa: E402

N = 11


def run(groups, data, flip=()):
    """groups: {클래스번호: tracker} — 클래스마다 그 판을 맡는 객체(통합이면 같은 YOLO 공유).
    flip: 점 순서가 검증 라벨과 반대인 클래스(예전 corner3 단일 모델은 k0 = 왼쪽 끝, 통합 라벨은 k0 = 오른쪽 끝)."""
    stats = {c: {"n": 0, "found": 0, "ends": [], "corner": [], "ok": [], "occ": [], "other": 0} for c in (0, 1)}
    for f in sorted((data / "images/val").glob("*.jpg")):
        lab = (data / "labels/val" / (f.stem + ".txt")).read_text().split()
        if not lab:
            continue
        gc = int(lab[0])
        bgr = cv2.imread(str(f))
        h, w = bgr.shape[:2]
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        cache = {}
        dets = {}
        for c, t in groups.items():
            key = id(t.model)
            if key not in cache:
                cache[key] = t.infer(rgb)
            dets[c] = t.predict(rgb, cache[key])
        k = np.asarray(lab[5:], float).reshape(-1, 3) * [w, h, 1]
        gt, vis = k[:N, :2], k[N:, 2] > 0
        s = stats[gc]
        s["n"] += 1
        s["other"] += bool(dets[1 - gc]["ok"])
        d = dets[gc]
        if not d["ok"]:
            continue
        if gc in flip:
            d = {**d, "pts": d["pts"][::-1], "vis": d["vis"][::-1]}
        s["found"] += 1
        e = np.linalg.norm(d["pts"] - gt, axis=1)
        s["ends"] += [float(e[0]), float(e[-1])]
        if gc == 1:
            s["corner"].append(float(e[N // 2]))
        t = groups[gc]
        s["ok"] += ((t.occlusion(d["vis"]) < 0.5) == vis).tolist()
        s["occ"] += (~vis).tolist()
    out = {}
    for c, s in stats.items():
        ok, occ = np.array(s["ok"], bool), np.array(s["occ"], bool)
        out[("tplate", "corner3")[c]] = {
            "images": s["n"], "detected": s["found"], "other_plate_false": s["other"],
            "end_px_median": round(float(np.median(s["ends"])), 2) if s["ends"] else None,
            "end_px_p95": round(float(np.percentile(s["ends"], 95)), 2) if s["ends"] else None,
            "end_px_max": round(float(np.max(s["ends"])), 2) if s["ends"] else None,
            "corner_px_median": round(float(np.median(s["corner"])), 2) if s["corner"] else None,
            "corner_px_max": round(float(np.max(s["corner"])), 2) if s["corner"] else None,
            "occluded_recall": round(float(ok[occ].mean()), 4) if occ.any() else None,
            "visible_acc": round(float(ok[~occ].mean()), 4) if (~occ).any() else None}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", default="outputs/seamdet/seam2_top/weights/last.pt")
    ap.add_argument("--data", default="datasets/seam2_yolo/top")
    ap.add_argument("--old-tplate", default="outputs/seamdet/tplate_top_clip2/weights/last.pt")
    ap.add_argument("--old-corner3", default="outputs/seamdet/corner3_photo_top/weights/last.pt")
    a = ap.parse_args()
    data = ROOT / a.data
    res = {}
    if Path(a.weights).exists():
        ts = trackers(a.weights)
        res["통합"] = run({t.cls: t for t in ts}, data)
    old = {0: trackers(a.old_tplate)[0], 1: trackers(a.old_corner3)[0]}
    res["예전 두 모델"] = run(old, data, flip=(1,))
    print(json.dumps(res, indent=1, ensure_ascii=False))
    if Path(a.weights).exists():
        (Path(a.weights).parent.parent / "eval_val.json").write_text(json.dumps(res, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
