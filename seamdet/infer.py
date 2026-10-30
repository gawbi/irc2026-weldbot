"""YOLO-seg 마스크 → 용접선 중심선(폴리라인) + 합성 정답 대비 평가.

  ~/seamdet-venv/bin/python -m seamdet.infer --weights outputs/seamdet/v1_s/weights/best.pt --data datasets/seamdet/v1 --split test_holdout

평가(픽셀 중심선 기준, 허용 tol px): 정밀도 = 예측 중심선 중 정답 선에서 tol 이내 비율, 재현율 = 정답 선 중 예측에서 tol 이내 비율.
이미지 성공 = 두 값 모두 ≥ 0.8. 바닥·모양·같은 색 여부별로도 집계(test_holdout 은 '처음 보는 모양/바닥' 일반화).
"""
from __future__ import annotations

import argparse
import json
import os
from collections import defaultdict

import cv2
import numpy as np

CLASSES = ["fillet", "butt"]


def thin(mask):
    """Zhang-Suen 세선화(0/1 uint8) — contrib 없는 OpenCV 용."""
    img = (mask > 0).astype(np.uint8)
    prev = None
    while prev is None or not np.array_equal(img, prev):
        prev = img.copy()
        for step in (0, 1):
            p = np.pad(img, 1)
            n = [p[:-2, 1:-1], p[:-2, 2:], p[1:-1, 2:], p[2:, 2:], p[2:, 1:-1], p[2:, :-2], p[1:-1, :-2], p[:-2, :-2]]
            b = sum(x.astype(np.int32) for x in n)
            a = sum(((n[i] == 0) & (n[(i + 1) % 8] == 1)).astype(np.int32) for i in range(8))
            if step == 0:
                c = (n[0] * n[2] * n[4] == 0) & (n[2] * n[4] * n[6] == 0)
            else:
                c = (n[0] * n[2] * n[6] == 0) & (n[0] * n[4] * n[6] == 0)
            img = img & ~((img == 1) & (b >= 2) & (b <= 6) & (a == 1) & c)
    return img


def polylines_from_mask(mask, min_len=8):
    """인스턴스 마스크 → 중심선 폴리라인들(픽셀, 끝점에서 이웃 따라가기 + 단순화)."""
    sk = thin(mask)
    out = []
    n, lab = cv2.connectedComponents(sk, connectivity=8)
    for k in range(1, n):
        ys, xs = np.nonzero(lab == k)
        if len(xs) < min_len:
            continue
        pts = set(zip(xs.tolist(), ys.tolist()))
        nb = lambda q: [(q[0] + dx, q[1] + dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx or dy) and (q[0] + dx, q[1] + dy) in pts]
        start = next((q for q in pts if len(nb(q)) == 1), next(iter(pts)))
        path, seen, cur = [start], {start}, start
        while True:
            nxt = [q for q in nb(cur) if q not in seen]
            if not nxt:
                break
            cur = nxt[0]; seen.add(cur); path.append(cur)
        poly = cv2.approxPolyDP(np.array(path, np.int32).reshape(-1, 1, 2), 1.5, False).reshape(-1, 2)
        out.append(poly.astype(float))
    return out


def predict_seams(model, img_bgr, conf=0.25):
    """→ [{"cls", "conf", "mask"(H×W uint8), "polylines"}]"""
    r = model.predict(img_bgr, conf=conf, retina_masks=True, verbose=False)[0]
    out = []
    if r.masks is None:
        return out
    for m, c, s in zip(r.masks.data.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
        mk = (m > 0.5).astype(np.uint8)
        out.append({"cls": int(c), "conf": float(s), "mask": mk, "polylines": polylines_from_mask(mk)})
    return out


def evaluate(weights, root, split, tol=4.0, conf=0.25, limit=0, vis_dir=None):
    from ultralytics import YOLO
    model = YOLO(weights)
    gts = [json.loads(l) for l in open(os.path.join(root, "gt", f"{split}.jsonl"))]
    if limit:
        gts = gts[:limit]
    agg = defaultdict(lambda: np.zeros(5))           # [예측 일치, 예측 전체, 정답 일치, 정답 전체, 성공 이미지]
    cnt = defaultdict(int)
    if vis_dir:
        os.makedirs(vis_dir, exist_ok=True)
    for k, g in enumerate(gts):
        img_path = next(p for ext in (".jpg", ".png", ".jpeg", ".bmp")
                        if os.path.exists(p := os.path.join(root, "images", split, g["name"] + ext)))
        img = cv2.imread(img_path)
        h, w = img.shape[:2]
        preds = predict_seams(model, img, conf)
        ok_img = True
        for c in range(len(CLASSES)):
            gt_line = np.zeros((h, w), np.uint8)
            for r in g["runs"]:
                if r["cls"] == c:
                    cv2.polylines(gt_line, [np.round(np.array(r["uv"])).astype(np.int32)], False, 1, 1)
            pr_line = np.zeros((h, w), np.uint8)
            for p in preds:
                if p["cls"] == c:
                    pr_line |= thin(p["mask"])
            dt_gt = cv2.distanceTransform(1 - gt_line, cv2.DIST_L2, 3)
            dt_pr = cv2.distanceTransform(1 - pr_line, cv2.DIST_L2, 3)
            tp_p, n_p = int((dt_gt[pr_line > 0] <= tol).sum()), int(pr_line.sum())
            tp_g, n_g = int((dt_pr[gt_line > 0] <= tol).sum()), int(gt_line.sum())
            prec = tp_p / n_p if n_p else (1.0 if n_g == 0 else 0.0)
            rec = tp_g / n_g if n_g else (1.0 if n_p == 0 else 0.0)
            if n_g or n_p:
                ok_img &= prec >= 0.8 and rec >= 0.8
            keys = ["all", f"cls:{CLASSES[c]}", f"floor:{g['floor']}", "same_color" if g["same_color"] else "diff_color",
                    f"view:{g.get('view', 'free')}"] + [f"shape:{s}" for s in set(g["shapes"])]
            for key in keys:
                agg[key][:4] += [tp_p, n_p, tp_g, n_g]
        for key in ["all", f"floor:{g['floor']}", "same_color" if g["same_color"] else "diff_color",
                    f"view:{g.get('view', 'free')}"] + [f"shape:{s}" for s in set(g["shapes"])]:
            agg[key][4] += ok_img
            cnt[key] += 1
        if vis_dir and k < 40:
            vis = img.copy()
            for r in g["runs"]:
                cv2.polylines(vis, [np.round(np.array(r["uv"])).astype(np.int32)], False, (60, 220, 60), 3)
            for p in preds:
                for pl in p["polylines"]:
                    cv2.polylines(vis, [pl.astype(np.int32)], False, (40, 40, 255) if p["cls"] == 0 else (255, 200, 40), 1)
            cv2.imwrite(os.path.join(vis_dir, f"{split}_{g['name']}.jpg"), vis)
    res = {}
    for key, v in sorted(agg.items()):
        res[key] = {"precision": round(v[0] / max(v[1], 1), 3), "recall": round(v[2] / max(v[3], 1), 3),
                    "image_success": round(v[4] / cnt[key], 3) if cnt[key] else None, "n_img": cnt.get(key)}
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--data", required=True, help="데이터셋 폴더(gt/ 포함)")
    ap.add_argument("--split", default="test_holdout")
    ap.add_argument("--tol", type=float, default=4.0)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--out", default="")
    ap.add_argument("--vis", default="")
    a = ap.parse_args()
    res = evaluate(a.weights, a.data, a.split, a.tol, a.conf, a.limit, a.vis or None)
    for k, v in res.items():
        print(f"{k:28s} P {v['precision']:.3f}  R {v['recall']:.3f}  img_ok {v['image_success']}  n {v['n_img']}")
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
