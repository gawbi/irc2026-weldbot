"""검증용 에피소드 분할 만들기 (11-13): 판이 놓인 자리(YOLO 시작 끝점)별로 나눈다.

    .venv/bin/python scripts/make_val_split.py real_tplate_v4          # config/splits/real_tplate_v4.json
    .venv/bin/python scripts/make_val_split.py real_corner3_v4

시연은 판을 타공판 구멍 간격(약 25 px)으로 옮겨 가며 찍었다 → 시작 끝점이 12 px 안에 모이는 시연을 한 '자리'로 묶는다.
끝점은 <이름>_mark/meta/trim_report.json 의 seam.per_episode (trim_episodes.py 가 YOLO 로 잰 값, 원본 번호로 환산).
분할 두 가지:
  pos1: 자리마다 1개씩 검증(val), 나머지 학습(train) — 본 자리에서의 일반화, 체크포인트 선택용.
  lpo : 가운데 자리 하나를 통째로 뺌(val_unseen) + 나머지 자리에서 1개씩(val_seen, pos1 과 같은 에피소드)
        — 학습에 없던 자리에 판을 놓았을 때 얼마나 나빠지는지(val_unseen 대 val_seen).
번호는 모두 원본 데이터셋 기준. _cut/_mark 에서는 scripts/remote_act/eval_offline.py 가 trim_report 로 바꿔 쓴다.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def positions(dataset, radius=12.0):
    report = json.loads((ROOT / "datasets" / f"{dataset}_mark" / "meta/trim_report.json").read_text(encoding="utf-8"))
    of = report["source_episode_of"]
    pts = {int(of[int(k)]): v["right"] for k, v in report["seam"]["per_episode"].items()}
    clusters = []
    for ep in sorted(pts):
        for c in clusters:
            if np.hypot(*(np.array(pts[ep]) - np.mean([pts[e] for e in c], 0))) < radius:
                c.append(ep)
                break
        else:
            clusters.append([ep])
    out = [{"start": [round(float(v), 1) for v in np.mean([pts[e] for e in c], 0)], "episodes": c} for c in clusters]
    return sorted(out, key=lambda p: (round(p["start"][1] / 15), p["start"][0])), pts


def interior(pos):
    """LPO 로 뺄 자리: 같은 줄에서 양옆에 이웃 자리가 있는 것 중 에피소드가 가장 적은 것(같으면 중심에 가까운 것)."""
    cen = np.mean([p["start"] for p in pos], 0)
    cand = []
    for p in pos:
        row = [q for q in pos if abs(q["start"][1] - p["start"][1]) < 15 and q is not p]
        if any(q["start"][0] < p["start"][0] for q in row) and any(q["start"][0] > p["start"][0] for q in row):
            cand.append(p)
    return min(cand, key=lambda p: (len(p["episodes"]), float(np.hypot(*(np.array(p["start"]) - cen)))))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("--seed", type=int, default=1000)
    a = ap.parse_args()
    pos, pts = positions(a.dataset)
    rng = np.random.default_rng(a.seed)
    every = sorted(e for p in pos for e in p["episodes"])
    pick = {i: int(rng.choice(p["episodes"])) for i, p in enumerate(pos)}
    val = sorted(pick.values())
    held = interior(pos)
    hi = pos.index(held)
    seen = sorted(v for i, v in pick.items() if i != hi)
    out = {
        "dataset": a.dataset, "made": time.strftime("%Y-%m-%d"), "seed": a.seed,
        "method": "판 자리(YOLO 시작 끝점 12 px 군집)별 분할 — scripts/make_val_split.py",
        "positions": pos,
        "splits": {
            "pos1": {"val": val, "train": [e for e in every if e not in val]},
            "lpo": {"held_position": held["start"], "val_unseen": held["episodes"], "val_seen": seen,
                    "train": [e for e in every if e not in held["episodes"] and e not in seen]},
        },
    }
    path = ROOT / "config/splits" / f"{a.dataset}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    s = out["splits"]
    print(f"{a.dataset}: 자리 {len(pos)}곳, 에피소드 {len(every)}개 → {path.relative_to(ROOT)}")
    print(f"  pos1: 검증 {s['pos1']['val']} ({len(s['pos1']['val'])}개), 학습 {len(s['pos1']['train'])}개")
    print(f"  lpo : 뺀 자리 {held['start']} = {held['episodes']}, 본 자리 검증 {s['lpo']['val_seen']}, 학습 {len(s['lpo']['train'])}개")


if __name__ == "__main__":
    main()
