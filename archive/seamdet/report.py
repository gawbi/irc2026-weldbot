"""학습 결과 평가 보고서(마크다운) — 여러 데이터셋·분할을 한 번에 평가하고 예측 그림을 붙인다.

  ~/seamdet-venv/bin/python -m seamdet.report --weights outputs/seamdet/v12_s/weights/best.pt \
      --sets datasets/seamdet/v2:test datasets/seamdet/v2:test_holdout datasets/seamdet/v1:test --out outputs/seamdet/overnight_report.md
"""
import argparse
import glob
import json
import os
import time

import cv2
import numpy as np

from seamdet.infer import evaluate

KEYS = ["all", "cls:fillet", "cls:butt", "view:wrist", "view:top", "view:free", "same_color", "diff_color"]


def grid(paths, out, cols=4, size=(320, 240)):
    tiles = [cv2.resize(cv2.imread(p), size) for p in paths]
    if not tiles:
        return False
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(out, np.vstack([np.hstack(tiles[k:k + cols]) for k in range(0, len(tiles), cols)]))
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--sets", nargs="+", required=True, help="데이터셋폴더:분할")
    ap.add_argument("--out", required=True)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--note", default="")
    a = ap.parse_args()
    od = os.path.dirname(os.path.abspath(a.out))
    stem = os.path.splitext(os.path.basename(a.out))[0]   # 같은 폴더에 보고서 여러 개 → 그림 이름 충돌 방지
    lines = [f"# 용접선 검출 평가 보고서", "", f"- 생성: {time.strftime('%Y-%m-%d %H:%M')}", f"- 가중치: `{a.weights}`",
             "- 지표: 중심선 기준(허용 4 px). 정밀도 = 예측 선 중 정답 근처 비율, 재현율 = 정답 선 중 예측된 비율,"
             " 이미지 성공 = 두 값 모두 ≥ 0.8", ""]
    if a.note:
        lines += [a.note, ""]
    results = {}
    for spec in a.sets:
        root, split = spec.rsplit(":", 1)
        tag = f"{os.path.basename(root.rstrip('/'))}_{split}"
        vis = os.path.join(od, f"vis_{stem}_{tag}")
        res = evaluate(a.weights, root, split, limit=a.limit, vis_dir=vis)
        results[tag] = res
        lines += [f"## {tag}", "", "| 구분 | 정밀도 | 재현율 | 이미지 성공 | 이미지 수 |", "|---|---|---|---|---|"]
        keys = [k for k in KEYS if k in res] + sorted(k for k in res if k.startswith(("floor:", "shape:")))
        for k in keys:
            v = res[k]
            succ = "-" if v["image_success"] is None else f"{v['image_success']:.0%}"
            lines.append(f"| {k} | {v['precision']:.3f} | {v['recall']:.3f} | {succ} | {v['n_img'] or '-'} |")
        g = os.path.join(od, f"grid_{stem}_{tag}.jpg")
        if grid(sorted(glob.glob(os.path.join(vis, "*.jpg")))[:16], g):
            lines += ["", f"![{tag}]({os.path.basename(g)})  (초록 = 정답, 빨강 = 필릿 예측, 하늘 = 맞대기 예측)"]
        lines.append("")
    json.dump(results, open(os.path.splitext(a.out)[0] + ".json", "w"), indent=1, ensure_ascii=False)
    open(a.out, "w", encoding="utf-8").write("\n".join(lines))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
