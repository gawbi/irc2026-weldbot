"""Fit "seam start in the top image -> approach waypoints and laser-on pose" from the demos (C).

    .venv/bin/python scripts/fit_seam_approach.py real_tplate_v1      # -> config/seam_approach_tplate.json

Labels come from scripts/seam_endpoints_from_laser.py (laser-on frame per demo) and the plate
position from weldbot/seam_endpoint.py on frame 0. For each fraction f of the approach (first
movement -> laser-on) a per-joint linear model pose = W @ [1, u, v] is fitted (u, v = detected right
end in pixels). Leave-one-out error is stored with the model. Also stored: the leader gripper value
that presses the laser button and the median laser-dot offset from the detected right end.
"""
import glob
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]
FRACTIONS = [0.33, 0.66, 1.0]


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "real_tplate_v1"
    from weldbot.seam_endpoint import SeamDetector
    det = SeamDetector()
    labels = json.loads((ROOT / "outputs/seam_endpoints" / f"{name}.json").read_text())
    files = sorted(glob.glob(str(ROOT / "datasets" / name / "data/*/*.parquet")))
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "observation.state", "action"])
                      for f in files])
    X, Y, press, offsets, used = [], {f: [] for f in FRACTIONS}, [], [], []
    for ep_s, lab in labels.items():
        if "start" not in lab:
            continue
        ep = int(ep_s)
        frame = cv2.imread(str(ROOT / "outputs/seam_endpoints" / name / f"ep{ep:03d}_frame0.png"))[..., ::-1]
        d = det.detect(frame)
        offset = np.array(lab["start"]) - np.array(d["right"])
        if not d["ok"] or abs(offset[1]) > 30:  # ep15: the dot label picked up something else
            continue
        g = data[data.episode_index == ep].sort_values("frame_index")
        S, A = np.stack(g["observation.state"].values), np.stack(g["action"].values)
        on = lab["start_frame"]
        moved = np.flatnonzero(np.abs(A[:, :6] - S[0, :6]).max(1) > 3)
        first = int(moved[0]) if len(moved) else 0
        X.append(d["right"])
        for f in FRACTIONS:
            Y[f].append(S[int(round(first + f * (on - first)))])
        press.append(float(np.median(A[on:on + 15, 6])))
        offsets.append(offset)
        used.append(ep)
    X = np.array(X, float)
    F = np.c_[np.ones(len(X)), X]
    model = {"_doc": __doc__.strip().splitlines()[0], "source": name, "episodes": used, "joints": JOINTS,
             "features": "[1, right_u_px, right_v_px] (640x480 top image)", "waypoints": []}
    for f in FRACTIONS:
        Yf = np.array(Y[f])
        W, *_ = np.linalg.lstsq(F, Yf, rcond=None)
        loo = []
        for i in range(len(X)):
            m = np.arange(len(X)) != i
            Wi, *_ = np.linalg.lstsq(F[m], Yf[m], rcond=None)
            loo.append(np.abs(F[i] @ Wi - Yf[i]))
        model["waypoints"].append({"fraction": f, "W": W.round(6).tolist(),
                                   "loo_mae_deg": np.mean(loo, 0).round(2).tolist()})
    model["laser_press_gripper"] = round(float(np.median(press)), 2)
    model["dot_offset_px"] = np.median(offsets, 0).round(1).tolist()
    out = ROOT / "config/seam_approach_tplate.json"
    out.write_text(json.dumps(model, indent=1, ensure_ascii=False))
    print(f"{out}: {len(used)} demos, press gripper {model['laser_press_gripper']}, dot offset {model['dot_offset_px']}")
    for w in model["waypoints"]:
        print(f"  f={w['fraction']}: LOO MAE " + " ".join(f"{j[:5]} {e}" for j, e in zip(JOINTS, w["loo_mae_deg"])))


if __name__ == "__main__":
    main()
