"""3090 에서 lerobot-train 과 같이 돌면서, 새 체크포인트가 생길 때마다 Hugging Face 모델 저장소(비공개)에 올린다.

    python upload_ckpts_hf.py --run /data/danny/outputs/irc2026/act_real_tplate_v4_100k \
        --repo danny1002/act_real_tplate_v4 --steps 100000 --pid <lerobot-train pid> --env .env.hf

저장소 구조는 danny1002/act_real_tplate_v1 과 같다: 브랜치 step-<6자리> = 그 step 의 pretrained_model,
main = 가장 최근에 올린 step. 받기: hf download <repo> --revision step-010000 --local-dir ...
- 다 쓴 체크포인트만 올린다: lerobot 은 checkpoints/<step> 을 다 저장한 뒤 checkpoints/last 링크를 바꾸므로
  last 가 가리키는 step 이하만 올린다.
- 올린 step 은 <run>/.hf_uploaded.json 에 적어 두어, 다시 띄워도(이어 학습) 같은 step 을 두 번 올리지 않는다.
- 네트워크 오류는 다음 확인(--every 초 뒤)에서 다시 시도한다.
- --full: 그 step 의 checkpoints/<step>/{pretrained_model,training_state} 도 올린다(이어 학습용, pull_runpod_to_hf.py 와 같은 구조).
- 끝: 마지막 step(--steps)까지 올렸거나, 학습 프로세스(--pid)가 끝난 뒤 남은 것까지 다 올렸을 때.
토큰은 --env 파일(HF_TOKEN=..., chmod 600)에서 이 프로세스에만 넣는다(~/.cache/huggingface 에 로그인을 남기지 않음).
"""
import argparse
import json
import os
from pathlib import Path
import time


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


def finished_steps(run):
    ck = run / "checkpoints"
    last = ck / "last"
    if not last.exists():
        return []
    limit = int(last.resolve().name)
    return sorted(int(p.name) for p in ck.iterdir()
                  if p.name.isdigit() and int(p.name) <= limit
                  and (p / "pretrained_model/model.safetensors").exists())


def alive(pid):
    if pid is None:
        return True
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:  # exists, owned by someone else
        return True


def readme(repo, run, done, total):
    cfg = json.loads((run / "checkpoints" / f"{max(done):06d}" / "pretrained_model/train_config.json").read_text())
    p, d = cfg["policy"], cfg["dataset"]
    rows = "\n".join(f"| {s:,} | `step-{s:06d}` |" for s in sorted(done))
    return f"""---
library_name: lerobot
tags: [act, so102, welding, laser]
---
# {repo.split('/')[-1]}

ACT, 데이터셋 `{d['repo_id']}`. {cfg['steps']:,} 스텝 중 {max(done):,} 스텝까지 올림(main = 가장 최근).
batch {cfg['batch_size']}, chunk {p['chunk_size']}, n_action_steps {p['n_action_steps']}, lr {p['optimizer_lr']},
backbone {p['vision_backbone']}, seed {cfg['seed']}. 3090 Ti 학습, {cfg['save_freq']:,} 스텝마다 저장.

| step | revision |
|---|---|
{rows}

    hf download {repo} --revision step-{max(done):06d} --local-dir outputs/hf_{repo.split('/')[-1]}_step-{max(done):06d}
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--repo", required=True)
    ap.add_argument("--steps", type=int, required=True)
    ap.add_argument("--pid", type=int)
    ap.add_argument("--env", default=".env.hf")
    ap.add_argument("--every", type=float, default=60.0)
    ap.add_argument("--full", action="store_true",
                    help="checkpoints/<step>/{pretrained_model,training_state} 도 올림 — lerobot-train --config_path=<repo> --resume=true 로 이어 학습")
    a = ap.parse_args()
    os.environ["HF_TOKEN"] = read_env(a.env)["HF_TOKEN"]
    from huggingface_hub import HfApi
    api = HfApi()
    api.create_repo(a.repo, private=True, exist_ok=True)
    state = a.run / ".hf_uploaded.json"
    log(f"감시 시작: {a.run} → {a.repo} (비공개), 학습 pid {a.pid}")
    while True:
        running = alive(a.pid)
        done = json.loads(state.read_text()) if state.exists() else []
        for step in [s for s in finished_steps(a.run) if s not in done] if a.run.exists() else []:
            folder = a.run / "checkpoints" / f"{step:06d}" / "pretrained_model"
            try:
                t0 = time.time()
                if a.full:  # + training_state under checkpoints/<step>/ (lerobot 0.6 Hub resume layout)
                    api.upload_folder(repo_id=a.repo, folder_path=folder.parent, path_in_repo=f"checkpoints/{step:06d}",
                                      commit_message=f"step {step} checkpoint")
                info = api.upload_folder(repo_id=a.repo, folder_path=folder, commit_message=f"step {step}")
                api.create_branch(a.repo, branch=f"step-{step:06d}", revision=info.oid, exist_ok=True)
                done.append(step)
                state.write_text(json.dumps(sorted(done)))
                api.upload_file(path_or_fileobj=readme(a.repo, a.run, done, a.steps).encode(), path_in_repo="README.md",
                                repo_id=a.repo, commit_message=f"README: step {step}")
                log(f"올림 step {step:,} → {a.repo}@step-{step:06d} ({time.time() - t0:.0f} s)")
            except Exception as exc:  # network / hub hiccup: try again next round
                log(f"step {step:,} 업로드 실패, 다음에 다시: {exc!r}")
                break
        if a.steps in done:
            log(f"마지막 step {a.steps:,}까지 올림 — 끝")
            return
        if not running:
            left = [s for s in finished_steps(a.run) if s not in done] if a.run.exists() else []
            if not left:
                log(f"학습 프로세스 끝남, 올린 step {sorted(done)} — 끝")
                return
        time.sleep(a.every)


if __name__ == "__main__":
    main()
