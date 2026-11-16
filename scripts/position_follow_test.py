"""정책이 판 위치를 어느 카메라에서 읽는지 재기 (로봇 안 씀, 11-13).

    .venv/bin/python scripts/position_follow_test.py --dataset real_tplate_v4_mark \
        --split config/splits/real_tplate_v4.json --policy outputs/hf_act_real_tplate_v4_mark_step-100000

시연은 판을 여러 자리(config/splits 의 positions)에 놓고 찍었다. 시작 장면(프레임 0)에서는 팔이 늘 같은 시작 자세라,
판이 어디 있는지는 영상으로만 알 수 있다. 그래서:
  - 시연 A 의 시작 관측에서 상단 영상만 '다른 자리 q 에 판이 놓인 시연 B'의 시작 영상으로 바꿔 넣는다(손목·관절은 A 그대로).
  - 정책이 예측한 첫 100스텝 궤적이 바뀐 양 Δ 를, 시연 평균 궤적의 자리 간 차 D = (자리 q 평균) - (A 의 자리 평균) 와 비교한다.
  - 따라가는 정도 r = <Δ, D> / <D, D>.  1 = 영상 속 판 자리로 완전히 따라감, 0 = 무시.
손목 영상만 바꾼 경우, 둘 다 바꾼 경우도 같이 잰다. 자리 평균은 그 자리의 모든 시연(4~6개) 첫 100스텝 평균이라
사람마다 다른 출발 타이밍은 평균으로 줄어든다. 관절 6개만 쓴다(그리퍼 제외).
주의: 시작 장면 한 순간만 본다. 용접선을 따라가는 중에는 관절 각도와 손목 영상에 이미 위치가 들어 있다.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts/remote_act"))
import eval_offline as E  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--split", type=Path, required=True)
    ap.add_argument("--policy", nargs="+", required=True)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    import torch
    from lerobot.policies import factory  # noqa: F401
    root = ROOT / "datasets" / a.dataset
    split = json.loads(a.split.read_text(encoding="utf-8"))
    report = root / "meta/trim_report.json"
    of = json.loads(report.read_text(encoding="utf-8")).get("source_episode_of") if report.exists() else None
    index = {int(s): i for i, s in enumerate(of)} if of is not None else None
    positions = [{"start": p["start"], "episodes": [index[e] if index else e for e in p["episodes"] if not index or e in index]}
                 for p in split["positions"]]
    ds = E.load_dataset(root, f"danny1002/{a.dataset}")
    actions = E.episode_actions(root)
    Ep = ds.meta.episodes
    img_keys = [k for k in ds.meta.features if k.startswith("observation.images.")]
    other_keys = [k for k in ds.meta.features if k.startswith("observation.") and k not in img_keys]
    first = {}
    for p in positions:
        for ep in p["episodes"]:
            x = ds[int(Ep["dataset_from_index"][ep])]
            first[ep] = {"task": x["task"], "other": {k: x[k] for k in other_keys},
                         "images": {k.split(".")[-1]: x[k].unsqueeze(0) for k in img_keys}}
    out = {"dataset": a.dataset, "positions": [p["start"] for p in positions], "results": []}
    for path in a.policy:
        cfg, policy, pre, post = E.load_policy(path, a.device)
        H = cfg.chunk_size
        mean = [np.mean([actions[ep][:H, :6] for ep in p["episodes"]], 0) for p in positions]
        num = {"top": 0.0, "wrist": 0.0, "both": 0.0, "state": 0.0, "all": 0.0}
        den, rows = 0.0, []
        mag = {"D": [], "top": [], "wrist": [], "both": [], "state": [], "all": []}
        near = {"top": [0.0, 0.0], "wrist": [0.0, 0.0]}   # 옆 자리(40 px 이내)만 따로
        for ia, pa in enumerate(positions):
            for A in pa["episodes"]:
                base = E.predict(policy, pre, post, first[A], first[A]["images"], H)[:, :6]
                for iq, pq in enumerate(positions):
                    if iq == ia:
                        continue
                    B = pq["episodes"][len(pq["episodes"]) // 2]
                    D = mean[iq] - mean[ia]
                    dd = float((D * D).sum())
                    den += dd
                    mag["D"].append(float(np.abs(D).mean()))
                    dist = float(np.hypot(*(np.array(pq["start"]) - np.array(pa["start"]))))
                    for which in ("top", "wrist", "both", "state", "all"):
                        im = dict(first[A]["images"])
                        for cam in {"top": ("top",), "wrist": ("wrist",), "both": ("top", "wrist"), "state": (),
                                    "all": ("top", "wrist")}[which]:
                            im[cam] = first[B]["images"][cam]
                        # state: 영상은 A 그대로 두고 관절 각도만 B 것 / all: 전부 B 것(= B 를 그대로 넣은 예측, 상한 참고)
                        src = first[B] if which in ("state", "all") else first[A]
                        delta = E.predict(policy, pre, post, src, im, H)[:, :6] - base
                        dot = float((delta * D).sum())
                        num[which] += dot
                        mag[which].append(float(np.abs(delta).mean()))
                        if which in ("top", "wrist") and dist < 40:
                            near[which][0] += dot
                            near[which][1] += dd
                    rows.append(dist)
        r = {k: round(v / den, 3) for k, v in num.items()}
        res = {"policy": str(path), "pairs": len(rows), "follow": r,
               "follow_near": {k: round(v[0] / v[1], 3) for k, v in near.items()},
               "mean_abs_deg": {k: round(float(np.mean(v)), 3) for k, v in mag.items()}}
        out["results"].append(res)
        print(f"{path}\n  쌍 {len(rows)}개 | 따라가는 정도: 상단만 바꿈 {r['top']:.2f}, 손목만 바꿈 {r['wrist']:.2f}, 둘 다 {r['both']:.2f}, "
              f"관절 각도만 바꿈 {r['state']:.2f}, 전부 바꿈(상한) {r['all']:.2f}"
              f" | 옆 자리(40 px 이내)만: 상단 {res['follow_near']['top']:.2f}, 손목 {res['follow_near']['wrist']:.2f}")
        m = res["mean_abs_deg"]
        print(f"  시연의 자리 간 궤적 차 평균 {m['D']:.2f}° | 예측이 바뀐 양: 상단만 {m['top']:.2f}°, 손목만 {m['wrist']:.2f}°, 둘 다 {m['both']:.2f}°", flush=True)
        del policy
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
        print(a.out)


if __name__ == "__main__":
    main()
