"""Label each demo's seam start/end in the top camera from the green laser dot (no hand labels).

    .venv/bin/python scripts/seam_endpoints_from_laser.py real_tplate_v1   # outputs/seam_endpoints/<name>.json

start = median dot position over the first 0.5 s of laser-on, end = over the last 0.5 s. Also saves
frame 0 of each episode (top camera, laser off) for template matching (weldbot/seam_endpoint.py).
"""
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def green_dot(rgb):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    m = ((hsv[..., 0] >= 45) & (hsv[..., 0] <= 90) & (hsv[..., 1] >= 90) & (hsv[..., 2] >= 200)).astype(np.uint8)
    n, _, st, cen = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    return cen[k] if 3 <= st[k, cv2.CC_STAT_AREA] <= 3000 else None


def main():
    name = sys.argv[1]
    root = ROOT / "datasets" / name
    from torchcodec.decoders import VideoDecoder
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ds = LeRobotDataset(f"weldbot/{name}", root=root)
    E = ds.meta.episodes
    out_dir = ROOT / "outputs/seam_endpoints" / name
    out_dir.mkdir(parents=True, exist_ok=True)
    files = sorted(root.glob("data/*/*.parquet"))
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "action"]) for f in files])
    result = {}
    for ep in range(ds.meta.total_episodes):
        g = data[data.episode_index == ep].sort_values("frame_index")
        grip = np.stack(g["action"].values)[:, 6]
        on = np.flatnonzero(grip < 17)
        key = "observation.images.top"
        path = root / ds.meta.video_path.format(video_key=key, chunk_index=int(E[f"videos/{key}/chunk_index"][ep]),
                                                file_index=int(E[f"videos/{key}/file_index"][ep]))
        dec = VideoDecoder(str(path))
        t0 = float(E[f"videos/{key}/from_timestamp"][ep])
        first = dec.get_frames_played_at([t0]).data[0].permute(1, 2, 0).numpy()
        cv2.imwrite(str(out_dir / f"ep{ep:03d}_frame0.png"), first[..., ::-1])
        rec = {"laser_on_frames": int(len(on))}
        if len(on):
            idx = on[::2]  # 15 Hz
            frames = dec.get_frames_played_at([t0 + i / ds.fps for i in idx]).data.permute(0, 2, 3, 1).numpy()
            pts = [(i, green_dot(f)) for i, f in zip(idx, frames)]
            pts = [(i, p) for i, p in pts if p is not None]
            if len(pts) >= 6:
                ii = np.array([i for i, _ in pts])
                P = np.array([p for _, p in pts])
                head = P[ii <= ii[0] + ds.fps * 0.5]
                tail = P[ii >= ii[-1] - ds.fps * 0.5]
                rec.update(start=np.median(head, 0).round(1).tolist(), end=np.median(tail, 0).round(1).tolist(),
                           dots=len(pts), start_frame=int(ii[0]), end_frame=int(ii[-1]))
        result[ep] = rec
        print(ep, rec, flush=True)
    (ROOT / "outputs/seam_endpoints" / f"{name}.json").write_text(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
