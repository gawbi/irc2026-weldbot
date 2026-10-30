"""합성 용접선 데이터셋 병렬 생성 → YOLO-seg 형식.

  python -m seamdet.gen_dataset --out datasets/seamdet/v1 --train 6000 --val 600 --test 300 --holdout 600 --workers 8
  python -m seamdet.gen_dataset --out /tmp/prev --preview 16          # 정답 띠를 그린 미리보기 격자만

out/images/{split}/NNNNNN.jpg, out/labels/{split}/NNNNNN.txt(cls x1 y1 ...), out/gt/{split}.jsonl(보이는 용접선 픽셀 폴리라인·장면 정보),
out/data.yaml. test_holdout = 학습에 없는 모양(hex_prism)·바닥(diamond) 이 하나 이상 들어간 장면.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
import time
from multiprocessing import Pool

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from seamdet.scene_gen import CLASSES, render_sample  # noqa: E402

SPLIT_SEED = {"train": 0, "val": 10_000_000, "test": 20_000_000, "test_holdout": 30_000_000}
_TEX = None


def _init():
    global _TEX
    os.environ.setdefault("MUJOCO_GL", "egl")
    os.environ.setdefault("PYOPENGL_PLATFORM", "egl")
    if os.environ["MUJOCO_GL"] == "egl":
        from weldbot.render import _patch_egl     # Thor: EGL 기본 디스플레이 주입
        _patch_egl()
    _TEX = tempfile.mkdtemp(prefix="seamtex_")


def _job(args):
    out, split, i, seed0, views = args
    try:
        img, labels, runs, meta = render_sample(seed0 + SPLIT_SEED[split] + i, _TEX, split, views)
    except Exception as e:                       # 드물게 메쉬 퇴화 등 → 건너뜀
        return split, i, None, repr(e)
    name = f"{i:06d}"
    cv2.imwrite(os.path.join(out, "images", split, name + ".jpg"), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
    with open(os.path.join(out, "labels", split, name + ".txt"), "w") as f:
        for cls, poly in labels:
            f.write(f"{cls} " + " ".join(f"{v:.5f}" for v in poly.ravel()) + "\n")
    gt = {"name": name, "floor": meta["floor"], "shapes": meta["shapes"], "same_color": meta["same_color"], "view": meta["view"],
          "runs": [{"cls": int(c), "uv": np.round(p, 1).tolist()} for c, p in runs]}
    return split, i, gt, None


def preview(out, n, seed0, views=None):
    _init()
    tiles = []
    for i in range(n):
        img, labels, runs, meta = render_sample(seed0 + i, _TEX, "train" if i % 4 else "test_holdout", views)
        vis = img.copy()
        for c, p in runs:
            cv2.polylines(vis, [np.round(p).astype(np.int32)], False, (255, 60, 60) if c == 0 else (60, 220, 255), 2)
        cv2.putText(vis, f"{meta['view']} {meta['floor']} {','.join(meta['shapes'])}{' same' if meta['same_color'] else ''}", (6, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1, cv2.LINE_AA)
        tiles.append(cv2.resize(vis, (320, 240)))
    cols = 4
    rows = [np.hstack(tiles[k:k + cols]) for k in range(0, len(tiles), cols)]
    os.makedirs(out, exist_ok=True)
    cv2.imwrite(os.path.join(out, "preview.jpg"), np.vstack(rows)[:, :, ::-1])
    print("preview →", os.path.join(out, "preview.jpg"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--train", type=int, default=6000)
    ap.add_argument("--val", type=int, default=600)
    ap.add_argument("--test", type=int, default=300)
    ap.add_argument("--holdout", type=int, default=600)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--preview", type=int, default=0)
    ap.add_argument("--views", default="free:1", help="시점 비율, 예: wrist:0.45,free:0.4,top:0.15 (v1 = free:1)")
    a = ap.parse_args()
    views = {k: float(v) for k, v in (t.split(":") for t in a.views.split(","))}
    if a.preview:
        return preview(a.out, a.preview, a.seed, views)
    counts = {"train": a.train, "val": a.val, "test": a.test, "test_holdout": a.holdout}
    for s in counts:
        os.makedirs(os.path.join(a.out, "images", s), exist_ok=True)
        os.makedirs(os.path.join(a.out, "labels", s), exist_ok=True)
    os.makedirs(os.path.join(a.out, "gt"), exist_ok=True)
    jobs = [(a.out, s, i, a.seed, views) for s, n in counts.items() for i in range(n)]
    gts = {s: [] for s in counts}
    t0, done, errs = time.time(), 0, 0
    with Pool(a.workers, initializer=_init) as pool:
        for split, i, gt, err in pool.imap_unordered(_job, jobs, chunksize=8):
            done += 1
            if gt is None:
                errs += 1
            else:
                gts[split].append(gt)
            if done % 500 == 0:
                print(f"{done}/{len(jobs)}  {done / (time.time() - t0):.1f} img/s  err {errs}", flush=True)
    for s, rows in gts.items():
        with open(os.path.join(a.out, "gt", f"{s}.jsonl"), "w") as f:
            for r in sorted(rows, key=lambda r: r["name"]):
                f.write(json.dumps(r) + "\n")
    with open(os.path.join(a.out, "data.yaml"), "w") as f:
        f.write(f"path: {os.path.abspath(a.out)}\ntrain: images/train\nval: images/val\ntest: images/test\n"
                f"names:\n" + "".join(f"  {k}: {n}\n" for k, n in enumerate(CLASSES)))
    print(f"완료 {done} 장, 실패 {errs}, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
