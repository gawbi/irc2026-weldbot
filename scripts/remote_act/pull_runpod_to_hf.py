"""RunPod ACT checkpoints → this laptop → Hugging Face (private), resumable (11-12).

    python scripts/remote_act/pull_runpod_to_hf.py --run act_real_corner3_v4_mark_100k \
        --repo danny1002/act_real_corner3_v4_mark --steps 100000

The pod has no HF token (we do not put one there), so this laptop pulls every finished
checkpoint over the pod's Jupyter (/files/, token from .env.runpod) and uploads it from here
(token from .env.hf, only in this process). Keeps watching until --steps is uploaded; run again
to pick up where it stopped (.hf_uploaded.json in the local copy).

HF repo layout:
    checkpoints/<step>/{pretrained_model,training_state}   lerobot 0.6's Hub resume layout:
        lerobot-train --config_path=<repo> --resume=true  resumes from the highest step on main
    <repo root> = pretrained_model of the latest step (loads like danny1002/act_real_tplate_v4)
    branch step-<6 digits> = the repo right after that step was added.
Local copy: outputs/runpod/<run>/checkpoints/<step>/{pretrained_model,training_state} — lerobot's
own checkpoint layout, so `lerobot-train --config_path=.../pretrained_model/train_config.json
--resume=true` works on it (see scripts/remote_act/README.md "RunPod" for the paths to override).
A checkpoint counts as finished when every file of both folders exists and has not changed for
--settle seconds (lerobot writes pretrained_model, then training_state, then moves "last").
"""
import argparse
import calendar
import json
import os
from pathlib import Path
import shutil
import time
import urllib.parse
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
UA = "Mozilla/5.0 (X11; Linux x86_64) jupyter-client"
POD_OUTS = "root/irc2026_act/outputs"
NEEDED = {"pretrained_model": {"config.json", "model.safetensors", "train_config.json"},
          "training_state": {"optimizer_state.safetensors", "optimizer_param_groups.json", "training_step.json",
                             "rng_state.safetensors"}}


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


class Pod:
    def __init__(self, url, token):
        self.url, self.hdr = url.rstrip("/"), {"Authorization": f"token {token}", "User-Agent": UA}

    def _get(self, path, timeout=60):
        return urllib.request.urlopen(urllib.request.Request(self.url + path, headers=self.hdr), timeout=timeout)

    def ls(self, rel):
        with self._get("/api/contents/" + urllib.parse.quote(rel) + "?content=1") as r:
            return json.load(r)["content"]

    def download(self, rel, dest, size):
        part = dest.with_suffix(dest.suffix + ".part")
        with self._get("/files/" + urllib.parse.quote(rel), timeout=120) as r, open(part, "wb") as f:
            shutil.copyfileobj(r, f, 8 << 20)
        if part.stat().st_size != size:
            part.unlink()
            raise IOError(f"{rel}: {part.stat().st_size} != {size} bytes")
        part.replace(dest)


def finished(pod, run, settle, save, total, skip=()):
    """{step: {sub: [(name, size)]}} for checkpoints whose files are all there and settled.
    The step folders are probed one by one: Jupyter routes any /api/contents/<…>/checkpoints URL
    to its own notebook-checkpoint API, so the checkpoints folder itself cannot be listed."""
    base = f"{POD_OUTS}/{run}/checkpoints"
    out = {}
    for s in [f"{n:06d}" for n in range(save, total + 1, save) if n not in skip]:
        files, ok = {}, True
        for sub, need in NEEDED.items():
            try:
                entries = [e for e in pod.ls(f"{base}/{s}/{sub}") if e["type"] == "file"]
            except Exception:
                ok = False
                break
            stamps = [calendar.timegm(time.strptime(e["last_modified"][:19], "%Y-%m-%dT%H:%M:%S"))  # UTC
                      for e in entries]
            if not need <= {e["name"] for e in entries} or (stamps and time.time() - max(stamps) < settle):
                ok = False
                break
            files[sub] = [(e["name"], e["size"]) for e in entries]
        if ok:
            out[int(s)] = files
    return out


def readme(repo, run, done, total, cfg):
    p, d = cfg["policy"], cfg["dataset"]
    rows = "\n".join(f"| {s:,} | `step-{s:06d}` |" for s in sorted(done))
    last = max(done)
    name = repo.split("/")[-1]
    return f"""---
library_name: lerobot
tags: [act, so102, welding, laser]
---
# {name}

ACT, 데이터셋 `{d['repo_id']}`. {cfg['steps']:,} 스텝 중 {last:,} 스텝까지 올림(main = 가장 최근).
batch {cfg['batch_size']}, chunk {p['chunk_size']}, n_action_steps {p['n_action_steps']}, lr {p['optimizer_lr']},
backbone {p['vision_backbone']}, seed {cfg['seed']}. RunPod A100 학습(`{run}`), {cfg['save_freq']:,} 스텝마다 저장.
루트 = 그 브랜치 step 의 pretrained_model(추론용). `checkpoints/<step>/{{pretrained_model,training_state}}` = 이어 학습용
(옵티마이저·RNG·step 포함, lerobot 0.6 의 Hub 이어 학습 구조 — main 의 가장 큰 step 에서 이어짐).

| step | revision |
|---|---|
{rows}

추론용으로 받기:

    hf download {repo} --revision step-{last:06d} --local-dir outputs/hf_{name}_step-{last:06d}

이어 학습(데이터셋 `{Path(d.get('root') or d['repo_id']).name}` 은 학습 컴퓨터에 따로 둠):

    lerobot-train --config_path={repo} --resume=true --dataset.root=<datasets>/{Path(d.get('root') or d['repo_id']).name} \\
        --output_dir=<outputs>/{run}_resume --num_workers=8
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True, help="RunPod outputs/<run>")
    ap.add_argument("--repo", required=True)
    ap.add_argument("--steps", type=int, default=100000)
    ap.add_argument("--save", type=int, default=10000, help="학습의 save_freq")
    ap.add_argument("--only", type=int, nargs="*", help="이 step 들만 (기본: 다 된 것 전부)")
    ap.add_argument("--every", type=float, default=120.0)
    ap.add_argument("--settle", type=float, default=60.0)
    ap.add_argument("--once", action="store_true", help="지금 다 된 것만 올리고 끝")
    a = ap.parse_args()
    rp = read_env(ROOT / ".env.runpod")
    pod = Pod(rp["RUNPOD_JUPYTER_URL"], rp["RUNPOD_JUPYTER_TOKEN"])
    os.environ["HF_TOKEN"] = read_env(ROOT / ".env.hf")["HF_TOKEN"]
    from huggingface_hub import HfApi
    api = HfApi()
    api.create_repo(a.repo, private=True, exist_ok=True)
    local = ROOT / "outputs/runpod" / a.run
    state = local / ".hf_uploaded.json"
    local.mkdir(parents=True, exist_ok=True)
    log(f"감시 시작: RunPod {a.run} → {a.repo} (비공개)")
    while True:
        done = json.loads(state.read_text()) if state.exists() else []
        ready = finished(pod, a.run, a.settle, a.save, a.steps, skip=done)
        todo = [s for s in sorted(ready) if s not in done and (not a.only or s in a.only)]
        for step in todo:
            ck = local / "checkpoints" / f"{step:06d}"
            try:
                t0 = time.time()
                for sub, files in ready[step].items():
                    (ck / sub).mkdir(parents=True, exist_ok=True)
                    for name, size in files:
                        dest = ck / sub / name
                        if not (dest.exists() and dest.stat().st_size == size):
                            pod.download(f"{POD_OUTS}/{a.run}/checkpoints/{step:06d}/{sub}/{name}", dest, size)
                t1 = time.time()
                # checkpoints/<step>/ = lerobot's Hub resume layout; repo root = that step's pretrained_model
                # (loads like the other ACT repos; same files, so the Hub stores them once).
                api.upload_folder(repo_id=a.repo, folder_path=ck, path_in_repo=f"checkpoints/{step:06d}",
                                  commit_message=f"step {step} checkpoint")
                info = api.upload_folder(repo_id=a.repo, folder_path=ck / "pretrained_model",
                                         commit_message=f"step {step} pretrained_model")
                api.create_branch(a.repo, branch=f"step-{step:06d}", revision=info.oid, exist_ok=True)
                done.append(step)
                state.write_text(json.dumps(sorted(done)))
                cfg = json.loads((ck / "pretrained_model/train_config.json").read_text())
                api.upload_file(path_or_fileobj=readme(a.repo, a.run, done, a.steps, cfg).encode(), path_in_repo="README.md",
                                repo_id=a.repo, commit_message=f"README: step {step}")
                log(f"올림 step {step:,} → {a.repo}@step-{step:06d} (받기 {t1 - t0:.0f} s, 올리기 {time.time() - t1:.0f} s)")
            except Exception as exc:  # network / hub / pod hiccup: try again next round
                log(f"step {step:,} 실패, 다음에 다시: {exc!r}")
                if "storage limit" in str(exc).lower():
                    log("HF 비공개 저장 공간이 꽉 참 — 공간을 비우거나 요금제를 올려야 함, 종료")
                    return
                break
        if a.once or a.steps in done or (a.only and set(a.only) <= set(done)):
            log(f"끝: 올린 step {sorted(done)}")
            return
        time.sleep(a.every)


if __name__ == "__main__":
    main()
