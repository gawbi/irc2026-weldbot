"""실사진 라벨(labelme 'linestrip' = 용접선을 따라 찍은 점) → YOLO-seg 띠 라벨 + 평가용 gt.jsonl.

라벨 이름은 fillet / butt. 합성 데이터와 같은 띠 두께(BAND_PX, 640 폭 기준)로 그려서 섞어 학습할 수 있다.

  pip install labelme && labelme real_imgs/ --labels fillet,butt --nodata      # Create LineStrip 으로 용접선을 따라 클릭
  python -m seamdet.labelme2yolo real_imgs/ datasets/seamdet/real_v1 --val 0.2
"""
import argparse
import glob
import json
import os
import random
import shutil

import cv2
import numpy as np

from seamdet.scene_gen import BAND_PX, CLASSES, W


def convert(src, out, val_frac=0.2, seed=0):
    files = sorted(glob.glob(os.path.join(src, "*.json")))
    random.Random(seed).shuffle(files)
    n_val = int(round(len(files) * val_frac))
    gts = {"train": [], "val": []}
    for k, jf in enumerate(files):
        split = "val" if k < n_val else "train"
        lab = json.load(open(jf, encoding="utf-8"))
        img_path = os.path.join(os.path.dirname(jf), lab["imagePath"])
        h, w = lab["imageHeight"], lab["imageWidth"]
        band = max(2, int(round(BAND_PX * w / W)))
        name = os.path.splitext(os.path.basename(jf))[0]
        for d in ("images", "labels"):
            os.makedirs(os.path.join(out, d, split), exist_ok=True)
        shutil.copy(img_path, os.path.join(out, "images", split, name + os.path.splitext(img_path)[1]))
        lines, runs = [], []
        for sh in lab["shapes"]:
            if sh["shape_type"] not in ("linestrip", "line") or sh["label"] not in CLASSES:
                continue
            cls = CLASSES.index(sh["label"])
            pts = np.array(sh["points"], float)
            mk = np.zeros((h, w), np.uint8)
            cv2.polylines(mk, [np.round(pts).astype(np.int32)], False, 255, band)
            for c in cv2.findContours(mk, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
                c = cv2.approxPolyDP(c, 1.0, True).reshape(-1, 2) / np.array([w, h], float)
                lines.append(f"{cls} " + " ".join(f"{v:.5f}" for v in c.ravel()))
            runs.append({"cls": cls, "uv": np.round(pts, 1).tolist()})
        open(os.path.join(out, "labels", split, name + ".txt"), "w").write("\n".join(lines) + ("\n" if lines else ""))
        gts[split].append({"name": name, "floor": "real", "shapes": ["real"], "same_color": True, "runs": runs})
    os.makedirs(os.path.join(out, "gt"), exist_ok=True)
    for s, rows in gts.items():
        with open(os.path.join(out, "gt", f"{s}.jsonl"), "w") as f:
            f.writelines(json.dumps(r) + "\n" for r in rows)
    print({s: len(r) for s, r in gts.items()})


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("out")
    ap.add_argument("--val", type=float, default=0.2)
    a = ap.parse_args()
    convert(a.src, a.out, a.val)
