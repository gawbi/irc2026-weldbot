"""lerobot-train that samples only the moving part of each episode (dataset files untouched).

    .venv/bin/python scripts/train_act_trimmed.py --dataset.root=datasets/real_corner3_v1 ... [lerobot-train args]

Real demos start and end at the same home pose (11-09: idle 1.9 s at the start, back home and
idle ~1 s at the end), so "home pose -> stay still" dominates and the policy never leaves home.
Training frames are restricted per episode to
  start: TRIM_LEAD_S before the first action that leaves the start pose by > MOVE_DEG,
  end:   up to the last frame farther than HOME_DEG from the start pose (the arrival home and
         the idle after it are not used as observations).
Action chunks still read the real future actions, so the return motion itself is still learned.
"""
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

MOVE_DEG = float(os.environ.get("TRIM_MOVE_DEG", 3))
HOME_DEG = float(os.environ.get("TRIM_HOME_DEG", 10))
TRIM_LEAD_S = float(os.environ.get("TRIM_LEAD_S", 0.3))


def episode_windows(root, fps):
    import glob
    import numpy as np
    import pandas as pd
    files = sorted(glob.glob(str(Path(root) / "data/*/*.parquet")))
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "index", "observation.state", "action"]) for f in files])
    windows = {}
    for ep, g in data.groupby("episode_index"):
        g = g.sort_values("index")
        state = np.stack(g["observation.state"].values)[:, :6]
        action = np.stack(g["action"].values)[:, :6]
        home = state[0]
        moved = np.flatnonzero(np.abs(action - home).max(1) > MOVE_DEG)
        away = np.flatnonzero(np.abs(state - home).max(1) > HOME_DEG)
        first = int(g["index"].iloc[0])
        start = max(0, int(moved[0]) - round(TRIM_LEAD_S * fps)) if len(moved) else 0
        end = int(away[-1]) + 1 if len(away) else len(g)
        windows[int(ep)] = (first + start, first + end, len(g))
    return windows


def main():
    root = next((a.split("=", 1)[1] for a in sys.argv if a.startswith("--dataset.root=")), None)
    if not root:
        sys.exit("--dataset.root=... 필요")
    info = json.loads((Path(root) / "meta/info.json").read_text())
    windows = episode_windows(root, info["fps"])
    kept = sum(e - s for s, e, _ in windows.values())
    total = sum(n for *_, n in windows.values())
    print(f"학습 프레임 {kept}/{total} ({kept/total*100:.1f}%) — 시작 {MOVE_DEG}° 움직이기 {TRIM_LEAD_S}s 전부터, "
          f"끝은 시작 자세 {HOME_DEG}° 안으로 돌아오기 전까지", flush=True)
    out = next((a.split("=", 1)[1] for a in sys.argv if a.startswith("--output_dir=")), None)

    from weldbot.fast_dataset import install
    install()
    import lerobot.scripts.lerobot_train as train
    base = train.EpisodeAwareSampler

    class TrimmedSampler(base):
        def __init__(self, dataset_from_indices, dataset_to_indices, *args, **kwargs):
            starts, ends = [], []
            for ep, (lo, hi) in enumerate(zip(dataset_from_indices, dataset_to_indices)):
                s, e, _ = windows[ep]
                assert lo <= s < e <= hi, (ep, lo, hi, s, e)
                starts.append(s)
                ends.append(e)
            super().__init__(starts, ends, *args, **kwargs)

    train.EpisodeAwareSampler = TrimmedSampler
    if out:  # lerobot-train refuses an existing output_dir, so the record sits next to it
        (Path(out).parent / f"{Path(out).name}_trim.json").write_text(json.dumps(
            {"move_deg": MOVE_DEG, "home_deg": HOME_DEG, "lead_s": TRIM_LEAD_S,
             "windows": {ep: [s, e] for ep, (s, e, _) in windows.items()}}, indent=1))
    train.main()


if __name__ == "__main__":
    main()
