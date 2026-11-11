"""T판 손목 카메라 YOLO-pose 데이터: 사람이 찍은 용접선 두 점(seam_yolo_view.py 의 '손목 라벨' 탭) → 상단과 같은 형식.

  .venv/bin/python -m seamdet.tplate_wrist_data --out datasets/tplate_yolo/wrist

  - 라벨: datasets/tplate_yolo/wrist_clicks.json {프레임 id: [[u,v],[u,v]](0..1) 또는 null(선 없음)}
  - 키포인트 N 개: 오른쪽 끝(k=0) → 왼쪽 끝. 앞 N 개 위치는 늘 v=2, 뒤 N 개는 가리면 v=0.
  - 가림: 손목 카메라는 공구와 함께 움직여서 공구가 늘 같은 자리를 가린다 → 모든 프레임의 빨간 공구 마스크 평균으로
    고정 공구 마스크를 만들고(wrist_tool_mask.png), 그 안에 든 점을 가림으로 본다. + 손 모양 합성 가림.
  - '선 없음' 프레임은 빈 라벨(음성 예).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import random
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from seamdet.tplate_data import N_KPT, hand_cutout, line_points, paste, yolo_line  # noqa: E402

POOL = ROOT / "datasets/tplate_yolo/wrist_pool"
CLICKS = ROOT / "datasets/tplate_yolo/wrist_clicks.json"
MASK = ROOT / "datasets/tplate_yolo/wrist_tool_mask.png"
PAD = (30, 30, 30, 30)


def tool_mask(rebuild=False):
    if MASK.exists() and not rebuild:
        return cv2.imread(str(MASK), cv2.IMREAD_GRAYSCALE) > 127
    acc, n = None, 0
    for f in sorted(POOL.glob("*.jpg")):
        hsv = cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2HSV)
        m = (((hsv[..., 0] < 12) | (hsv[..., 0] > 160)) & (hsv[..., 1] > 70) & (hsv[..., 2] > 60)).astype(np.float32)
        acc = m if acc is None else acc + m
        n += 1
    m = (acc / n > 0.3).astype(np.uint8)   # 레이저가 켜지면 원통이 노랗게 보여서 절반 기준은 좁음
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(m, cnts, -1, 1, -1)
    m = cv2.dilate(m, np.ones((15, 15), np.uint8))
    cv2.imwrite(str(MASK), m * 255)
    return m > 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="datasets/tplate_yolo/wrist")
    ap.add_argument("--val-episodes", default="26,27,28")
    ap.add_argument("--synthetic", type=float, default=1.5, help="선 있는 프레임 1장당 손 합성 장 수")
    a = ap.parse_args()
    out = ROOT / a.out
    val = {int(e) for e in a.val_episodes.split(",")}
    clicks = json.loads(CLICKS.read_text())
    mask = tool_mask()
    H, W = mask.shape
    rng, nrng = random.Random(0), np.random.default_rng(0)
    counts = {"train": [0, 0, 0], "val": [0, 0, 0]}   # 선 있음, 선 없음, 합성
    for split in ("train", "val"):
        for d in ("images", "labels"):
            (out / d / split).mkdir(parents=True, exist_ok=True)
    for fid, pts01 in sorted(clicks.items()):
        ep = int(fid.split("_ep")[1][:3])
        split = "val" if ep in val else "train"
        rgb = cv2.cvtColor(cv2.imread(str(POOL / f"{fid}.jpg")), cv2.COLOR_BGR2RGB)
        cv2.imwrite(str(out / "images" / split / f"{fid}.jpg"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        if pts01 is None:
            (out / "labels" / split / f"{fid}.txt").write_text("")
            counts[split][1] += 1
            continue
        p = np.asarray(pts01, float) * [W, H]
        right, left = (p[0], p[1]) if p[0, 0] >= p[1, 0] else (p[1], p[0])
        pts = line_points(right, left)
        xi = np.clip(np.round(pts).astype(int), 0, [W - 1, H - 1])
        vis = ~mask[xi[:, 1], xi[:, 0]]
        (out / "labels" / split / f"{fid}.txt").write_text(yolo_line(pts, vis, (W, H), PAD) + "\n")
        counts[split][0] += 1
        k = int(a.synthetic) + (rng.random() < a.synthetic - int(a.synthetic))
        for j in range(k):
            img, occ = paste(rgb, hand_cutout(nrng, size=2.0), pts, nrng)
            sstem = f"syn_{fid}_{j}"
            cv2.imwrite(str(out / "images" / split / f"{sstem}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            (out / "labels" / split / f"{sstem}.txt").write_text(yolo_line(pts, vis & ~occ, (W, H), PAD) + "\n")
            counts[split][2] += 1
    flip = list(range(N_KPT))[::-1] + list(range(N_KPT, 2 * N_KPT))[::-1]
    (out / "data.yaml").write_text(
        f"path: {out}\ntrain: images/train\nval: images/val\nkpt_shape: [{2 * N_KPT}, 3]\n"
        f"flip_idx: {flip}\nnames:\n  0: tplate_seam\n")
    print(json.dumps({"선있음/없음/합성": counts}, ensure_ascii=False))


if __name__ == "__main__":
    main()
