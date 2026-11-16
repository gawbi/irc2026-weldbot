"""ACT 체크포인트 오프라인 평가 (로봇 안 씀, 11-13): 검증 에피소드 + 스트레스 시험 + 실행 방식 비교.

    # 로컬 (저장소 루트에서)
    .venv/bin/python scripts/remote_act/eval_offline.py --dataset-root datasets/real_tplate_v4 \
        --policy outputs/hf_act_real_tplate_v4_step-100000 outputs/hf_act_real_tplate_v4_step-050000 \
        --split config/splits/real_tplate_v4.json --name pos1 --part val --suite stress --out outputs/eval/x.json
    # 실행 방식(n_action_steps / 시간 앙상블) 비교: 매 프레임 예측해서 계산
    ... --temporal --episodes 3,12
    # 학습용 에피소드 번호만 출력 (run_act_3090.sh 가 --dataset.episodes 에 넣음)
    ... --dataset-root <root> --split <json> --name pos1 --part train --print-episodes

무엇을 재나: 데이터셋 프레임 t 의 관측을 넣어 예측한 행동 묶음(chunk, 100스텝)과 사람 시연 행동 t..t+99 의
관절별 절대 차(°, 그리퍼는 %). 검증 에피소드(학습에서 뺀 것)로 재야 과적합이 보인다.
- suite clean: 그대로. mini: + 밝기·흐림 몇 개. stress: 밝기·색·흐림·잡음·JPEG·가림·카메라 끊김·이동 전부.
- 이동(shift_*)은 '정답이 바뀌어야 하는' 변화라 오차가 늘어도 나쁜 게 아니다(위치를 보는 정도 = 민감도).
  나머지는 정답이 그대로인 변화라 오차가 덜 늘수록 강건하다.
- 분할 파일(config/splits/<원본>.json)은 원본 데이터셋 에피소드 번호 기준이고, _cut/_mark 데이터셋은
  meta/trim_report.json 의 source_episode_of 로 번호를 바꿔 준다.
이 파일은 lerobot·torch·numpy·pandas·cv2 만 쓴다(원격 학습 컴퓨터에 그대로 복사해서 실행).
"""
import argparse
import glob
import json
from pathlib import Path
import sys
import time

import numpy as np


# ---------- 분할 ----------
def resolve_episodes(root, split_path, name, part):
    """분할 파일의 원본 에피소드 번호 → 이 데이터셋(root)의 에피소드 번호 목록."""
    split = json.loads(Path(split_path).read_text(encoding="utf-8"))
    src = split["splits"][name][part]
    report = Path(root) / "meta/trim_report.json"
    if report.exists():
        of = json.loads(report.read_text(encoding="utf-8")).get("source_episode_of")
        if of is not None:
            index = {int(s): i for i, s in enumerate(of)}
            return [index[e] for e in src if e in index]
    return list(src)


# ---------- 스트레스 조건: {"top": (1,3,H,W) float 0..1, "wrist": ...} -> 같은 모양 ----------
def _both(fn):
    return lambda im, i: {k: fn(v, k, i) for k, v in im.items()}


def _only(role, fn):
    return lambda im, i: {k: (fn(v, k, i) if k == role else v) for k, v in im.items()}


def _blur(v, k, i, sigma_top=1.5):
    from torchvision.transforms.v2 import functional as F
    s = sigma_top * v.shape[-1] / 640.0  # 같은 '장면 기준' 흐림: 손목(1280)은 2배
    ksz = int(2 * round(3 * s) + 1)
    return F.gaussian_blur(v, [ksz, ksz], [s, s])


def _noise(v, k, i, sigma=0.03):
    import torch
    g = torch.Generator().manual_seed(1000 + i + (0 if k == "top" else 7))
    return (v + sigma * torch.randn(v.shape, generator=g)).clamp(0, 1)


def _jpeg(v, k, i, q=30):
    import cv2
    import torch
    img = (v[0].permute(1, 2, 0).numpy() * 255).round().astype(np.uint8)[..., ::-1]
    dec = cv2.imdecode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_COLOR)
    return torch.from_numpy(dec[..., ::-1].copy()).permute(2, 0, 1)[None].float() / 255.0


def _shift(dx, dy):
    def fn(v, k, i):
        import torch.nn.functional as F
        H, W = v.shape[-2:]
        p = F.pad(v, (max(dx, 0), max(-dx, 0), max(dy, 0), max(-dy, 0)), mode="replicate")
        y0, x0 = max(-dy, 0), max(-dx, 0)
        return p[..., y0:y0 + H, x0:x0 + W]
    return fn


def _light_right(v, k, i, low=0.75):
    import torch
    ramp = torch.linspace(1.0, low, v.shape[-1])  # 11-12 측정: 오른쪽으로 갈수록 최대 25% 어두움
    return v * ramp


def _contrast(v, k, i, c=0.8):
    m = v.mean()
    return ((v - m) * c + m).clamp(0, 1)


def _cast(v, k, i):
    import torch
    return (v * torch.tensor([0.92, 1.0, 1.08]).view(1, 3, 1, 1)).clamp(0, 1)


def _patch(v, k, i):
    v = v.clone()
    H, W = v.shape[-2:]
    v[..., int(.08 * H):int(.25 * H), int(.80 * W):int(.93 * W)] = 0.5  # 판·팔 밖 구석의 회색 물체
    return v


def _strip(v, k, i):
    v = v.clone()
    v[..., :, :int(.04 * v.shape[-1])] *= 0.15  # 왼쪽 끝 케이블 같은 어두운 띠
    return v


SUITES = {
    "clean": ["clean"],
    "mini": ["clean", "bright-20", "blur", "light_right"],
    "stress": ["clean", "bright-20", "bright+20", "light_right", "contrast-20", "color_cast", "blur", "noise",
               "jpeg30", "patch", "strip", "wrist_black", "top_black", "shift_x+10", "shift_y+10", "shift_y+30"],
}
CONDITIONS = {
    "clean": lambda im, i: im,
    "bright-20": _both(lambda v, k, i: v * 0.8),
    "bright+20": _both(lambda v, k, i: (v * 1.2).clamp(0, 1)),
    "light_right": _only("top", _light_right),
    "contrast-20": _both(_contrast),
    "color_cast": _both(_cast),
    "blur": _both(_blur),
    "noise": _both(_noise),
    "jpeg30": _both(_jpeg),
    "patch": _only("top", _patch),
    "strip": _only("top", _strip),
    "wrist_black": _only("wrist", lambda v, k, i: v * 0),
    "top_black": _only("top", lambda v, k, i: v * 0),
    "shift_x+10": _only("top", _shift(10, 0)),
    "shift_y+10": _only("top", _shift(0, 10)),
    "shift_y+30": _only("top", _shift(0, 30)),
}
SENSITIVITY = {"shift_x+10", "shift_y+10", "shift_y+30", "top_black", "wrist_black"}  # 정답이 바뀌거나 정보가 없어지는 조건


# ---------- 데이터 ----------
def load_dataset(root, repo_id):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    return LeRobotDataset(repo_id, root=root, video_backend="pyav")


def episode_actions(root):
    import pandas as pd
    files = sorted(glob.glob(str(Path(root) / "data/*/*.parquet")))
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "action"]) for f in files])
    return {int(ep): np.stack(g.sort_values("frame_index")["action"].values) for ep, g in data.groupby("episode_index")}


def collect(ds, actions, episodes, horizon, stride):
    """[{ep, t(에피소드 안), images(uint8), other, task, gt}] — 영상은 한 번만 푼다."""
    import torch
    E = ds.meta.episodes
    img_keys = [k for k in ds.meta.features if k.startswith("observation.images.")]
    other_keys = [k for k in ds.meta.features if k.startswith("observation.") and k not in img_keys]
    out = []
    for ep in episodes:
        lo, n = int(E["dataset_from_index"][ep]), len(actions[ep])
        for t in range(0, n - horizon, stride):
            x = ds[lo + t]
            out.append({"ep": ep, "t": t, "task": x["task"],
                        "images": {k: (x[k] * 255).round().to(torch.uint8) for k in img_keys},
                        "other": {k: x[k] for k in other_keys},
                        "gt": actions[ep][t:t + horizon]})
    return out


def load_policy(path, device):
    from lerobot.configs import PreTrainedConfig
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors
    cfg = PreTrainedConfig.from_pretrained(path)
    cfg.device = device
    policy = get_policy_class(cfg.type).from_pretrained(path, config=cfg).to(device).eval()
    pre, post = make_pre_post_processors(cfg, pretrained_path=path,
                                         preprocessor_overrides={"device_processor": {"device": device}})
    return cfg, policy, pre, post


def predict(policy, pre, post, sample, images, horizon):
    """images: {"top": (1,3,H,W) float, ...} -> (horizon, action_dim) numpy, 실제 단위(°, %)."""
    import torch
    batch = {f"observation.images.{k}": v for k, v in images.items()}
    batch.update({k: v.unsqueeze(0) for k, v in sample["other"].items()})
    batch["task"] = [sample["task"]]
    with torch.no_grad():
        chunk = policy.predict_action_chunk(pre(batch))
        return post(chunk.reshape(-1, chunk.shape[-1])).reshape(horizon, -1).cpu().numpy()


def as_float(sample):
    return {k.split(".")[-1]: v.unsqueeze(0).float() / 255.0 for k, v in sample["images"].items()}


# ---------- 평가 ----------
def evaluate(policy_path, samples, suite, device, log=print):
    cfg, policy, pre, post = load_policy(policy_path, device)
    H = cfg.chunk_size
    res = {}
    t0 = time.time()
    for name in SUITES[suite]:
        errs = []
        for i, s in enumerate(samples):
            out = predict(policy, pre, post, s, CONDITIONS[name](as_float(s), i), H)
            errs.append(np.abs(out - s["gt"]))                    # (H, D)
        e = np.stack(errs)                                        # (N, H, D)
        r = {"joint_deg": round(float(e[..., :6].mean()), 3), "grip_pct": round(float(e[..., 6].mean()), 3),
             "per_joint": [round(float(v), 3) for v in e.mean((0, 1))]}
        if name == "clean":
            q = H // 4
            r["by_horizon"] = [round(float(e[:, a:a + q, :6].mean()), 3) for a in range(0, H, q)]
            per_ep = {}
            for s, x in zip(samples, e):
                per_ep.setdefault(s["ep"], []).append(float(x[:, :6].mean()))
            r["per_episode"] = {int(k): round(float(np.mean(v)), 3) for k, v in per_ep.items()}
            first = [(s, predict(policy, pre, post, s, as_float(s), H)) for s in samples if s["t"] == 0]
            r["start_move"] = {int(s["ep"]): [round(float(np.abs(o[-1, :6] - o[0, :6]).max()), 1),
                                              round(float(np.abs(s["gt"][-1, :6] - s["gt"][0, :6]).max()), 1)]
                               for s, o in first}
        res[name] = r
    base = res["clean"]["joint_deg"]
    for name, r in res.items():
        r["ratio"] = round(r["joint_deg"] / base, 3)
    robust = [r["ratio"] for n, r in res.items() if n != "clean" and n not in SENSITIVITY]
    summary = {"policy": str(policy_path), "chunk": H, "samples": len(samples), "clean_deg": base,
               "worst_ratio": round(max(robust), 3) if robust else None,
               "mean_ratio": round(float(np.mean(robust)), 3) if robust else None,
               "seconds": round(time.time() - t0, 1), "conditions": res}
    del policy
    return summary


def replan_actions(P, n):
    """P[t] = t 에서 예측한 chunk (T, H, D). n 스텝마다 다시 예측해 앞 n개를 쓸 때 실제로 보내는 행동 (T, D)."""
    return np.stack([P[(t // n) * n][t % n] for t in range(len(P))])


def ensemble_actions(P, coeff):
    """ACT 시간 앙상블(lerobot ACTTemporalEnsembler 와 같은 식): 시각 t 의 행동 = t 를 덮는 모든 예측의 가중 평균,
    가중치 w_i = exp(-coeff * i), i = 0 이 가장 오래된 예측."""
    T, H, _ = P.shape
    w = np.exp(-coeff * np.arange(H))
    sent = np.zeros(P.shape[::2], dtype=np.float64)
    for t in range(T):
        s0 = max(0, t - H + 1)
        ww = w[:t - s0 + 1]
        sent[t] = sum(ww[j] * P[s0 + j][t - s0 - j] for j in range(t - s0 + 1)) / ww.sum()
    return sent


def temporal_analysis(policy_path, ds, actions, episodes, device, coeff=0.01, log=print):
    """매 프레임에서 chunk 를 예측해 두고(관측은 시연 그대로), 실행 방식별로 '실제로 보냈을 행동'을 만들어 비교.
    replan N: N스텝마다 다시 예측해 그 chunk 의 앞 N개를 씀(n_action_steps=N). ensemble: ACT 시간 앙상블.
    오차 = 사람 행동과의 관절 평균 절대 차(°), 떨림 = 행동 2차 차분의 평균 절대값(°/step², 작을수록 부드러움)."""
    import torch
    cfg, policy, pre, post = load_policy(policy_path, device)
    H = cfg.chunk_size
    E = ds.meta.episodes
    img_keys = [k for k in ds.meta.features if k.startswith("observation.images.")]
    other_keys = [k for k in ds.meta.features if k.startswith("observation.") and k not in img_keys]
    modes = {f"replan{n}": n for n in (100, 50, 25, 10, 1)}
    acc = {m: {"err": [], "jerk": []} for m in list(modes) + ["ensemble"]}
    ms = []
    for ep in episodes:
        lo, gt = int(E["dataset_from_index"][ep]), actions[ep]
        T = len(gt)
        P = np.zeros((T, H, gt.shape[1]), np.float32)
        for t in range(T):
            x = ds[lo + t]
            s = {"task": x["task"], "other": {k: x[k] for k in other_keys}}
            t0 = time.perf_counter()
            P[t] = predict(policy, pre, post, s, {k.split(".")[-1]: x[k].unsqueeze(0) for k in img_keys}, H)
            if device != "cpu":
                torch.cuda.synchronize()
            ms.append((time.perf_counter() - t0) * 1e3)
        for m, n in modes.items():
            sent = replan_actions(P, n)
            acc[m]["err"].append(np.abs(sent - gt)[:, :6].mean())
            acc[m]["jerk"].append(np.abs(np.diff(sent[:, :6], 2, axis=0)).mean())
        sent = ensemble_actions(P, coeff)
        acc["ensemble"]["err"].append(np.abs(sent - gt)[:, :6].mean())
        acc["ensemble"]["jerk"].append(np.abs(np.diff(sent[:, :6], 2, axis=0)).mean())
        log(f"  ep{ep}: {T}프레임, " + ", ".join(f"{m} {acc[m]['err'][-1]:.2f}°" for m in acc))
    human = float(np.mean([np.abs(np.diff(actions[ep][:, :6], 2, axis=0)).mean() for ep in episodes]))
    return {"policy": str(policy_path), "episodes": list(map(int, episodes)), "coeff": coeff,
            "infer_ms_median": round(float(np.median(ms[5:])), 1), "infer_ms_p95": round(float(np.percentile(ms[5:], 95)), 1),
            "human_jerk": round(human, 4),
            "modes": {m: {"err_deg": round(float(np.mean(v["err"])), 3), "jerk": round(float(np.mean(v["jerk"])), 4)}
                      for m, v in acc.items()}}


def table(results, suite):
    names = [Path(r["policy"]).name if "step" in Path(r["policy"]).name else "/".join(Path(r["policy"]).parts[-4:-1])
             for r in results]
    w = max(18, max(len(n) for n in names) + 1)
    lines = ["조건".ljust(14) + "".join(n[-w + 1:].rjust(w) for n in names)]
    for c in SUITES[suite]:
        tag = "*" if c in SENSITIVITY else " "
        cells = [f"{r['conditions'][c]['joint_deg']:.2f}° ×{r['conditions'][c]['ratio']:.2f}" for r in results]
        lines.append((c + tag).ljust(14) + "".join(x.rjust(w) for x in cells))
    lines.append("최악 배율".ljust(14) + "".join(f"×{r['worst_ratio']}".rjust(w) if r["worst_ratio"] else "".rjust(w) for r in results))
    lines.append("(* = 민감도 조건: 정답이 바뀌거나 정보가 없어짐 — 최악 배율 계산에서 뺌)")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset-root", type=Path, required=True)
    ap.add_argument("--repo-id", help="기본 danny1002/<폴더 이름>")
    ap.add_argument("--policy", nargs="*", default=[], help="pretrained_model 폴더들")
    ap.add_argument("--episodes", help="쉼표로 구분한 이 데이터셋의 에피소드 번호")
    ap.add_argument("--split", type=Path, help="config/splits/<원본>.json")
    ap.add_argument("--name", default="pos1", help="분할 이름")
    ap.add_argument("--part", default="val")
    ap.add_argument("--print-episodes", action="store_true", help="에피소드 번호를 [..] 로 출력하고 끝")
    ap.add_argument("--suite", choices=list(SUITES), default="clean")
    ap.add_argument("--stride", type=int, default=50, help="chunk 시작 간격(프레임)")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--threads", type=int, default=0, help="CPU 스레드 수 제한(0 = 그대로)")
    ap.add_argument("--temporal", action="store_true", help="실행 방식 비교(매 프레임 예측, 느림)")
    ap.add_argument("--out", type=Path, help="결과 JSON")
    a = ap.parse_args()
    root = a.dataset_root.resolve()
    if a.episodes:
        episodes = [int(e) for e in a.episodes.split(",")]
    elif a.split:
        episodes = resolve_episodes(root, a.split, a.name, a.part)
    else:
        sys.exit("--episodes 또는 --split 필요")
    if a.print_episodes:
        print(json.dumps(episodes).replace(" ", ""))
        return
    if not a.policy:
        sys.exit("--policy 필요")
    import torch
    if a.threads:
        torch.set_num_threads(a.threads)
    ds = load_dataset(root, a.repo_id or f"danny1002/{root.name}")
    actions = episode_actions(root)
    meta = {"dataset": root.name, "episodes": episodes, "split": str(a.split) if a.split else None,
            "name": a.name if a.split else None, "part": a.part if a.split else None, "stride": a.stride}
    if a.temporal:
        results = []
        for p in a.policy:
            print(f"실행 방식 비교: {p}", flush=True)
            r = temporal_analysis(p, ds, actions, episodes, a.device, log=lambda m: print(m, flush=True))
            results.append(r)
            print(f"  추론 {r['infer_ms_median']} ms (95% {r['infer_ms_p95']} ms), 사람 떨림 {r['human_jerk']}")
            for m, v in r["modes"].items():
                print(f"  {m:10s} 오차 {v['err_deg']:.3f}°  떨림 {v['jerk']:.4f}")
        out = {**meta, "temporal": results}
    else:
        from lerobot.configs import PreTrainedConfig
        from lerobot.policies import factory  # noqa: F401  정책 종류(act 등) 등록 — 없으면 config 를 못 읽음
        H = PreTrainedConfig.from_pretrained(a.policy[0]).chunk_size
        t0 = time.time()
        samples = collect(ds, actions, episodes, H, a.stride)
        print(f"{root.name}: 에피소드 {episodes} → 표본 {len(samples)}개 (영상 푸는 데 {time.time() - t0:.0f}초)", flush=True)
        results = []
        for p in a.policy:
            r = evaluate(p, samples, a.suite, a.device)
            results.append(r)
            print(f"  {p}: clean {r['clean_deg']}°" + (f", 최악 ×{r['worst_ratio']}" if r["worst_ratio"] else "") +
                  f" ({r['seconds']}초)", flush=True)
        print(table(results, a.suite))
        out = {**meta, "suite": a.suite, "results": results}
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
        print(a.out)


if __name__ == "__main__":
    main()
