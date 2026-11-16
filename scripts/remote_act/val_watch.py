"""lerobot-train 과 같이 돌면서, 새 체크포인트마다 검증 에피소드(학습에서 뺀 것)로 오프라인 평가 → <run>/val.jsonl (11-13).

    python val_watch.py --run <OUT> --dataset-root <DATA>/<DATASET> --split splits/real_tplate_v4.json \
        --name pos1 --parts val --steps 100000 --pid <lerobot-train pid> [--device cuda] [--suite mini]

- 평가는 eval_offline.py(같은 폴더)를 따로 띄워서 한다(끝나면 메모리를 돌려줌). 학습 GPU 가 빠듯하면 --device cpu.
- 한 줄 = 한 체크포인트: {"step": 10000, "val": {"clean": 1.83, "bright-20": 1.85, ...}, "per_episode": {...}}
  LPO 분할이면 --parts val_seen,val_unseen 으로 두 묶음을 따로 잰다.
- 평가가 3번 연속 실패한 step 은 건너뛴다(기록에 error 로 남김). 학습은 건드리지 않는다.
끝: 마지막 step(--steps)까지 쟀거나, 학습 프로세스가 끝난 뒤 남은 것까지 다 쟀을 때.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

from upload_ckpts_hf import alive, finished_steps, log

HERE = Path(__file__).resolve().parent


def evaluate(a, step, part):
    out = a.run / f".val_{step:06d}_{part}.json"
    cmd = [sys.executable, str(HERE / "eval_offline.py"), "--dataset-root", str(a.dataset_root), "--split", str(a.split),
           "--name", a.name, "--part", part, "--suite", a.suite, "--device", a.device, "--stride", str(a.stride),
           "--policy", str(a.run / "checkpoints" / f"{step:06d}" / "pretrained_model"), "--out", str(out)]
    if a.threads:
        cmd += ["--threads", str(a.threads)]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=3600)
    if r.returncode != 0 or not out.exists():
        raise RuntimeError((r.stderr or r.stdout).strip().splitlines()[-1][:300] if (r.stderr or r.stdout).strip() else "출력 없음")
    res = json.loads(out.read_text(encoding="utf-8"))["results"][0]
    out.unlink()
    return ({c: v["joint_deg"] for c, v in res["conditions"].items()}, res["conditions"]["clean"]["per_episode"],
            res["conditions"]["clean"]["grip_pct"], res["samples"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--dataset-root", type=Path, required=True)
    ap.add_argument("--split", type=Path, required=True)
    ap.add_argument("--name", default="pos1")
    ap.add_argument("--parts", default="val")
    ap.add_argument("--steps", type=int, required=True)
    ap.add_argument("--pid", type=int)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--suite", default="mini")
    ap.add_argument("--stride", type=int, default=50)
    ap.add_argument("--threads", type=int, default=0)
    ap.add_argument("--every", type=float, default=60.0)
    a = ap.parse_args()
    parts = a.parts.split(",")
    path = a.run / "val.jsonl"
    fails = {}
    log(f"검증 시작: {a.run.name}, 분할 {a.split.name}:{a.name} {parts}, {a.suite}, {a.device}")
    while True:
        running = alive(a.pid)
        done = {json.loads(line)["step"] for line in path.read_text(encoding="utf-8").splitlines()} if path.exists() else set()
        for step in [s for s in finished_steps(a.run) if s not in done] if a.run.exists() else []:
            rec, t0 = {"step": step}, time.time()
            try:
                for part in parts:
                    conds, per_ep, grip, n = evaluate(a, step, part)
                    rec[part] = conds
                    rec[f"{part}_per_episode"] = per_ep
                    rec[f"{part}_grip_pct"] = grip
                    rec[f"{part}_samples"] = n
            except Exception as exc:  # 평가 실패는 학습과 무관: 다음 확인 때 다시, 3번이면 포기
                fails[step] = fails.get(step, 0) + 1
                log(f"step {step:,} 검증 실패({fails[step]}/3): {exc!r}"[:400])
                if fails[step] < 3:
                    break
                rec = {"step": step, "error": repr(exc)[:300]}
            with open(path, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            if "error" not in rec:
                log(f"step {step:,}: " + ", ".join(f"{p} {rec[p]['clean']:.2f}°" for p in parts) +
                    f" ({time.time() - t0:.0f} s)")
        done = {json.loads(line)["step"] for line in path.read_text(encoding="utf-8").splitlines()} if path.exists() else set()
        if a.steps in done:
            log(f"마지막 step {a.steps:,}까지 검증 — 끝")
            return
        if not running and not [s for s in finished_steps(a.run) if s not in done]:
            log(f"학습 프로세스 끝남, 검증한 step {sorted(done)} — 끝")
            return
        time.sleep(a.every)


if __name__ == "__main__":
    main()
