"""Extract a demo episode as display frames for the GUI's ghost overlay (operator view only).

    .venv/bin/python scripts/make_reference.py real_tplate_v1 19      # outputs/gui/reference/real_tplate_v1_ep019/

Writes top/00000.jpg ... and wrist/00000.jpg ... at --fps (raw camera orientation, wrist scaled to
640 wide) and meta.json (fps, frame count, laser on/off seconds from the leader gripper, seam ends
detected on frame 0). Nothing here touches the dataset or what gets recorded.
"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("episode", type=int)
    ap.add_argument("--fps", type=float, default=10.0)
    a = ap.parse_args()
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from torchcodec.decoders import VideoDecoder
    from weldbot.seam_endpoint import SeamDetector
    root = ROOT / "datasets" / a.dataset
    ds = LeRobotDataset(f"weldbot/{a.dataset}", root=root)
    E = ds.meta.episodes
    ep = a.episode
    out = ROOT / "outputs/gui/reference" / f"{a.dataset}_ep{ep:03d}"
    files = sorted(root.glob("data/*/*.parquet"))
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "action"]) for f in files])
    grip = np.stack(data[data.episode_index == ep].sort_values("frame_index")["action"].values)[:, 6]
    on = np.flatnonzero(grip < 17)
    length = int(E["length"][ep])
    times = np.arange(0, length / ds.fps, 1 / a.fps)
    meta = {"dataset": a.dataset, "episode": ep, "fps": a.fps, "frames": len(times),
            "seconds": round(length / ds.fps, 2),
            "laser_on_s": round(on[0] / ds.fps, 2) if len(on) else None,
            "laser_off_s": round(on[-1] / ds.fps, 2) if len(on) else None}
    for role, width in (("top", 640), ("wrist", 640)):
        key = f"observation.images.{role}"
        path = root / ds.meta.video_path.format(video_key=key, chunk_index=int(E[f"videos/{key}/chunk_index"][ep]),
                                                file_index=int(E[f"videos/{key}/file_index"][ep]))
        dec = VideoDecoder(str(path))
        t0 = float(E[f"videos/{key}/from_timestamp"][ep])
        (out / role).mkdir(parents=True, exist_ok=True)
        for s in range(0, len(times), 60):
            batch = dec.get_frames_played_at([t0 + t for t in times[s:s + 60]]).data.permute(0, 2, 3, 1).numpy()
            for i, rgb in enumerate(batch):
                if role == "top" and s + i == 0:
                    d = SeamDetector().detect(rgb)
                    meta["seam"] = {"right": d["right"], "left": d["left"], "score": round(d["score"], 3)}
                h = round(rgb.shape[0] * width / rgb.shape[1])
                img = cv2.resize(rgb, (width, h), interpolation=cv2.INTER_AREA) if rgb.shape[1] != width else rgb
                cv2.imwrite(str(out / role / f"{s + i:05d}.jpg"), img[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 75])
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1))
    print(f"완료: {out} ({len(times)}프레임 × 2, 레이저 {meta['laser_on_s']}~{meta['laser_off_s']}초)", flush=True)


if __name__ == "__main__":
    main()
