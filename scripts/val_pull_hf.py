"""HF 에 올라오는 체크포인트를 노트북이 받아서 검증 에피소드로 평가 (11-13). 3090 은 학습만 하므로 검증은 여기서.

    .venv/bin/python scripts/val_pull_hf.py --repo danny1002/act_real_tplate_v4_mark_valaug --dataset real_tplate_v4_mark \
        --split config/splits/real_tplate_v4.json --name pos1 --parts val --steps 100000

- 저장소의 step-XXXXXX 브랜치(= upload_ckpts_hf.py 가 올린 체크포인트)를 보고, 새 step 마다
  outputs/hf_<저장소 이름>_step-<step>/ 에 받고 scripts/remote_act/eval_offline.py(--suite stress)로 평가한다.
- 결과: outputs/eval/<저장소 이름>_val.jsonl (한 줄 = 한 체크포인트: 조건별 관절 오차(°), 에피소드별 오차).
- 토큰은 .env.hf 에서 이 프로세스에만 넣는다(출력하지 않음). 저장소가 아직 없으면 기다린다.
- 밤새 돌리기: systemd-run --user --collect --unit=weldbot-val-pull-<이름> --property=WorkingDirectory=$PWD \
      $PWD/.venv/bin/python scripts/val_pull_hf.py ...   (로그: journalctl --user -u weldbot-val-pull-<이름>)
끝: --steps 까지 평가했을 때. GPU 는 체크포인트마다 1~2분만 쓴다.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def read_env(path):
    out = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#") and "=" in line:
            k, v = line.split("=", 1)
            out[k.strip()] = v.strip().strip('"').strip("'")
    return out


def log(msg):
    print(time.strftime("%m-%d %H:%M:%S"), msg, flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repo", required=True)
    ap.add_argument("--dataset", required=True, help="datasets/<이름> (정책이 학습한 데이터셋)")
    ap.add_argument("--split", type=Path, required=True)
    ap.add_argument("--name", default="pos1")
    ap.add_argument("--parts", default="val")
    ap.add_argument("--steps", type=int, required=True)
    ap.add_argument("--suite", default="stress")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--every", type=float, default=120.0)
    ap.add_argument("--env", type=Path, default=ROOT / ".env.hf")
    a = ap.parse_args()
    os.environ["HF_TOKEN"] = read_env(a.env)["HF_TOKEN"]
    from huggingface_hub import HfApi, snapshot_download
    api = HfApi()
    short = a.repo.split("/")[-1]
    path = ROOT / "outputs/eval" / f"{short}_val.jsonl"
    path.parent.mkdir(parents=True, exist_ok=True)
    parts, fails = a.parts.split(","), {}
    log(f"검증 받기 시작: {a.repo} → {path.relative_to(ROOT)} ({a.dataset}, {a.split.name}:{a.name} {parts}, {a.suite})")
    while True:
        done = {json.loads(line)["step"] for line in path.read_text(encoding="utf-8").splitlines()} if path.exists() else set()
        try:
            names = [b.name for b in api.list_repo_refs(a.repo).branches]
        except Exception as exc:  # 저장소가 아직 없음 / 네트워크
            names = []
            log(f"저장소 확인 실패(다음에 다시): {type(exc).__name__}")
        steps = sorted(int(n.split("-")[1]) for n in names if n.startswith("step-") and n.split("-")[1].isdigit())
        for step in [s for s in steps if s not in done]:
            folder = ROOT / "outputs" / f"hf_{short}_step-{step:06d}"
            rec, t0 = {"step": step, "policy": str(folder.relative_to(ROOT))}, time.time()
            try:
                snapshot_download(a.repo, revision=f"step-{step:06d}", local_dir=folder)
                for part in parts:
                    out = path.parent / f".{short}_{step:06d}_{part}.json"
                    r = subprocess.run([sys.executable, str(ROOT / "scripts/remote_act/eval_offline.py"),
                                        "--dataset-root", str(ROOT / "datasets" / a.dataset), "--split", str(a.split),
                                        "--name", a.name, "--part", part, "--suite", a.suite, "--device", a.device,
                                        "--policy", str(folder), "--out", str(out)],
                                       capture_output=True, text=True, timeout=3600, cwd=ROOT)
                    if r.returncode != 0 or not out.exists():
                        raise RuntimeError((r.stderr or r.stdout or "출력 없음").strip().splitlines()[-1][:300])
                    res = json.loads(out.read_text(encoding="utf-8"))["results"][0]
                    out.unlink()
                    rec[part] = {c: v["joint_deg"] for c, v in res["conditions"].items()}
                    rec[f"{part}_per_episode"] = res["conditions"]["clean"]["per_episode"]
                    rec[f"{part}_grip_pct"] = res["conditions"]["clean"]["grip_pct"]
                    rec[f"{part}_by_horizon"] = res["conditions"]["clean"]["by_horizon"]
                    rec[f"{part}_worst_ratio"] = res["worst_ratio"]
            except Exception as exc:
                fails[step] = fails.get(step, 0) + 1
                log(f"step {step:,} 실패({fails[step]}/3): {exc!r}"[:400])
                if fails[step] < 3:
                    break
                rec = {"step": step, "error": repr(exc)[:300]}
            with open(path, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            if "error" not in rec:
                log(f"step {step:,}: " + ", ".join(f"{p} {rec[p]['clean']:.2f}° (최악 ×{rec[f'{p}_worst_ratio']})" for p in parts) +
                    f" ({time.time() - t0:.0f} s)")
        done = {json.loads(line)["step"] for line in path.read_text(encoding="utf-8").splitlines()} if path.exists() else set()
        if a.steps in done:
            log(f"마지막 step {a.steps:,}까지 평가 — 끝")
            return
        time.sleep(a.every)


if __name__ == "__main__":
    main()
