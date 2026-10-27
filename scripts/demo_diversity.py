"""시범 데이터 다양성 측정: 같은 작업끼리 '같은 진행 시점'의 목표 토치 끝 위치(용접선 좌표계)가 에피소드마다 얼마나 다른가.
scripts/lerobot_docker.sh python scripts/demo_diversity.py"""
import glob, json, sys
import numpy as np, pandas as pd
R = sys.argv[1] if len(sys.argv) > 1 else "datasets/weldbot/weld_multi_seamframe"
fs = sorted(glob.glob(f"{R}/data/*/*.parquet"))
df = pd.concat([pd.read_parquet(f, columns=["episode_index", "action"]) for f in fs])
ok = sorted([r for r in json.load(open("datasets/raw_multi/manifest.json")) if not r.get("skip")], key=lambda r: r["idx"])
files = sorted(glob.glob("datasets/raw_multi/ep_*.npz"))
A = np.stack(df["action"].values); E = df["episode_index"].values
out = {}
for kind in ["fillet", "lap", "butt", "circle"]:
    for weave in ["none", "zigzag"]:
        eps = [i for i, r in enumerate(ok) if r["kind"] == kind and r["weave"] == weave]
        T, L, W = [], [], []
        for e in eps:
            arc = np.load(files[e])["arc"]; w = A[E == e][arc, :3]   # 아크 켠 구간(실제 용접)만
            tw = np.linspace(0, 1, len(w)); W.append(np.stack([np.interp(np.linspace(0, 1, 100), tw, w[:, k]) for k in range(3)], 1))
            a = A[E == e][:, :3]; L.append(len(a)); t = np.linspace(0, 1, len(a)); tt = np.linspace(0, 1, 100)
            T.append(np.stack([np.interp(tt, t, a[:, k]) for k in range(3)], 1))
        T = np.array(T) * 1000
        sd = T.std(0).mean(0); W = np.array(W) * 1000; sw = W.std(0).mean(0)
        out[f"{kind}/{weave}"] = {"n": len(eps), "frames": [int(min(L)), int(max(L))], "std_all_mm": sd.round(2).tolist(), "std_weld_mm": sw.round(2).tolist()}
        print(f"{kind:6s}/{weave:6s} n={len(eps)} 전체 {sd.round(1)} mm | 용접 구간만 {sw.round(2)} mm (x=진행, y=옆, z=위)")
json.dump(out, open("experiments/E79_demo_diversity.json", "w"), indent=1)
